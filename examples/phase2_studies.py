#!/usr/bin/env python3
"""PHASE-2 ENGINEERING STUDIES (headless, reproducible, no GUI) — ADVANCED ENGINEERING MODE study harness.

Studies (spec §23 operating envelope, §24 long duration, §25 pointing-error budget, §38 counterfactuals A–E,
§39 isolation triples, §40 sensor sensitivity, §44/§45 master acceptance + historical baseline, addendum §12/§13/§16
direction envelope / tracking operating envelope / candidate drive over the threshold sweep).

Every run goes through the REAL execution path of the package:
  drive_design.experiment.run_spec_advanced  (project_for_spec -> build_scenario -> apply_to_scenario(record)
  -> advanced.mode.resolve -> advanced.drivetrain.apply_advanced -> advanced.engine.engine_for(...).run).
The only exception is the IMU-parameter variation of the sensor study (and the budget's "sensor noise off" delta): there
the same steps are executed by `_run_mirrored` (a line-by-line copy of advanced/runner.run_spec_advanced) with one
instance-level substitution `scenario.imu = IMU(IMUParameters(...))` (the core's own class and declared fields, seed kept)
before apply_advanced. `parity` checks that the mirror reproduces run_spec_advanced bit-exactly when nothing is substituted.
Nothing under src/ is edited; no physical parameter, drag coefficient, tolerance, sea state or component is changed to make
anything pass. Results are SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED.

Usage (Windows or Linux, from the project root):
  python examples/phase2_studies.py all --out phase2_out --user-project path/to/user_project.json [--jobs 2] [--quick]
  python examples/phase2_studies.py counterfactual|isolation|envelope|budget|sensitivity|candidate|acceptance|parity ...
Runs are cached in <out>/cache/<key>.json (key = hash of the run descriptor), so studies share runs and an interrupted
invocation resumes. --quick = screening only (long runs shortened to 20 s, 120 s runs skipped, reduced grids).

CONSTANTS (no hidden tuning; every number is VERIFIED / DERIVED / ASSUMED-labelled / presentation-only)
  | name                    | value                         | status                                                              |
  | REQUIREMENT_DEG         | 0.25 (CLI --requirement-deg)  | USER: pointing requirement set in the user's GUI session (THRESHOLD §2; the saved project stores 2.0) |
  | SECONDARY_REQUIREMENT   | project display value (2.0)   | USER PROJECT FILE value, reported as a second column                 |
  | PASS_FRACTION           | 0.99                          | ASSUMED verdict rule: ≥99 % of t ≥ settle samples within requirement |
  | MARGINAL_FRACTION       | 0.90                          | ASSUMED verdict rule: 90–99 % within requirement -> MARGINAL         |
  | SATURATION_FAIL         | 0.05                          | DERIVED from the project: drive_design.experiment.evaluate_run 'works' needs saturation_fraction < .05 |
  | SETTLE_S                | drive_design.demand.SETTLE_S  | project constant (ASSUMED start-up settle window, 0.3 s)             |
  | LATCH_WINDOW_S          | 1.0                           | ASSUMED: current limit active ≥90 % of the final 1 s = latched (lock lost) |
  | WINDOW_S                | 10.0                          | presentation: window length for windowed RMS                        |
  | SINGLE_RUN_DOMINANCE    | 2.0                           | ASSUMED (review S1-1 fix): a single run names ESTIMATOR / TRACKING only when that component's RMS is ≥ 2× the other; otherwise JOINT (unresolved by one run — command and actuator errors are correlated through the same wave motion) |
  | CF_MATERIALITY          | 0.10                          | ASSUMED (review S1-1 fix): a 2×2 counterfactual delta is material when removing the factor cuts pointing RMS by ≥ 10 % of the base |
  | COURSE                  | 70°->110° at 5°/s from 1 s    | identical to examples/drive_design_envelope.COURSE (ROOT_CAUSE runs) |
  | bus (KBMS)              | DriveSpec(library_bus=True): the library DC-equivalent bus √3·480 Vac (drive_design.products.pmsm_equivalent_bus) | ASSUMED (KBMS record has no bus); the same value the design record (PREV, CAND) is sized with and the CAND drive runs; recorded ASSUMED, never USER (RT6-01) |
  | sensor-study levels     | see SENSOR_VARIANTS           | SYNTHETIC PARAMETRIC STUDY (multiples of the fixture IMU values; not product data) |
  | encoder variants        | HEIDENHAIN ECN 1313 8192 cts; Netzer DS-58 17 bit | VERIFIED records / VERIFIED ordered option          |
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import platform
import sys
import time
from pathlib import Path

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
HERE = Path(__file__).resolve().parent
SRC = HERE.parent / 'src'
if SRC.is_dir() and str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

LABEL_VALIDATION = 'SOFTWARE-VERIFIED, NOT PHYSICALLY VALIDATED'
GT_LABEL = 'DIAGNOSTIC ONLY — NOT A SENSOR'
SYNTH_LABEL = 'SYNTHETIC PARAMETRIC STUDY'
REQUIREMENT_DEG = 0.25
PASS_FRACTION = 0.99
MARGINAL_FRACTION = 0.90
SATURATION_FAIL = 0.05
LATCH_WINDOW_S = 1.0
WINDOW_S = 10.0
SINGLE_RUN_DOMINANCE = 2.0       # ASSUMED (see CONSTANTS)
CF_MATERIALITY = 0.10            # ASSUMED (see CONSTANTS)
JOINT_SINGLE = 'JOINT ESTIMATOR×TRACKING (single run, unresolved)'
JOINT_CF = 'JOINT (ESTIMATOR × TRACKING)'
D2R = math.pi / 180.
COURSE = dict(type='COURSE CHANGE', initial_heading_rad=70. * D2R, target_heading_rad=110. * D2R, rate_rad_s=5. * D2R, start_s=1.)
KBMS = 'reference.kollmorgen.kbms-35x01-a'
PLE080 = 'reference.neugart.ple080-i-5'
ENCODERS = {'ECN1313': dict(record_id='reference.heidenhain.768295-03'),
            'NETZER17': dict(record_id='reference.netzer-precision-p.ds-58-absolute-rotary-electric-encoder', resolution_bits=17)}
DRIVE_TEXT = {'USER': "user's applied design (synthetic.baseline.motor ×2 + maxon GP 42 C 203115, ratio 12.25; record PID) — historical binding",
              'PREV': 'design record KBMS-35X01-A ×2 + Neugart PLE080 i=5 (drive of the previous long-duration failure) — historical binding',
              'CAND': 'CANDIDATE executable drivetrain: KBMS-35X01-A LEVEL A motor model ×2 + PLE080 i=5 record (verified gear inertia), '
                      'bus √3·480 Vac ASSUMED (library DC-equivalent bus), record PID gains — ADVANCED binding'}
EST_TEXT = {'HCF': 'HISTORICAL_CF', 'AIDED': 'AIDED_CF (eps 0.10 ASSUMED aid error)', 'GT': f'GROUND_TRUTH_DIAGNOSTIC — {GT_LABEL}'}
CTRL_TEXT = {'HIST': 'HISTORICAL_PID (record gains)', 'TA': 'TRAVEL_AWARE_PID (record gains, AZ unwrap, stop-aware anti-windup)',
             'TA_DESIGN': 'TRAVEL_AWARE_PID + per-axis design_axis (rotor inertia, back-EMF, electrical lag)'}
# SYNTHETIC PARAMETRIC STUDY: multiples / offsets of the fixture IMU (gyro 2e-4 rad/s, accel 2e-3 m/s² per sample, zero bias)
SENSOR_VARIANTS = {
    'imu_noise_off': dict(gyro_noise_std=0.0, accelerometer_noise_std=0.0),
    'gyro_noise_x10': dict(gyro_noise_std=2e-3),
    'accel_noise_x10': dict(accelerometer_noise_std=2e-2),
    'gyro_bias_0.01dps': dict(gyro_bias=(0.01 * D2R, 0.01 * D2R, 0.0)),
    'gyro_bias_0.1dps': dict(gyro_bias=(0.1 * D2R, 0.1 * D2R, 0.0)),
    'accel_bias_0.02': dict(accelerometer_bias=(0.02, 0.0, 0.0)),
}


# ============================================================================ run descriptors
def desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=20., drive='PREV', est='HCF', ctrl='HIST',
         num='AUTO', enc=None, imu=None, seed=None):
    """A run is a plain dict (hashable to a cache key). base 'new' = ex.scenario_spec on a fresh project (ROOT_CAUSE
    scenarios); 'user' = the user's project (spec_from_project) with only sea/wind/maneuver/duration replaced."""
    d = dict(base=base, sea=sea, V=float(V), frm=float(frm), man=man, T=float(T), drive=drive, est=est, ctrl=ctrl,
             num=num, enc=enc, imu=imu)
    if seed is not None:
        d['seed'] = int(seed)
    return d


KBMS_DRIVES = ('PREV', 'CAND')      # drives whose design record (and, for CAND, executable motor) use the KBMS library bus
_KBMS_BUS = []


def kbms_bus_V():
    """The KBMS DC-equivalent bus of the library spec (drive_design.products.pmsm_equivalent_bus, ASSUMED): PREV / CAND are sized and run with it."""
    if not _KBMS_BUS:
        from marine_sat_sim.drive_design.products import library_candidates
        _KBMS_BUS.append(float(next(m for m in library_candidates()[0] if m.id == KBMS).V_bus))
    return _KBMS_BUS[0]


CACHE_KBMS_BUS_V = math.sqrt(3.)*480.     # the KBMS bus of every existing PREV / CAND cache entry (Phase-2/3 runs 2026-11-01..06, before G-074)


def key_of(d):
    """Cache key. RT6-01: a PREV / CAND run depends on the KBMS DC-equivalent bus. The existing entries were all computed with √3·480 V
    (CACHE_KBMS_BUS_V; the √2·480 of G-074 never reached a cached run), which is again the library bus, so their keys stay; any other bus
    enters the key and an entry made with another bus is never reused silently."""
    if d.get('drive') in KBMS_DRIVES and kbms_bus_V() != CACHE_KBMS_BUS_V:
        d = dict(d, kbms_bus_V=round(kbms_bus_V(), 6))
    return hashlib.sha1(json.dumps(d, sort_keys=True).encode()).hexdigest()[:16]


def short(d):
    s = f"{d['base']}:{d['sea']}:{d['V']:g}m/s@{d['frm']:g}:{d['man']}:{d['T']:g}s:{d['drive']}:{d['est']}:{d['ctrl']}"
    if d['num'] != 'AUTO':
        s += f":{d['num']}"
    if d['enc']:
        s += f":enc={d['enc']}"
    if d['imu']:
        s += f":imu={d['imu']}"
    return s


# ============================================================================ worker side (imports deferred)
_USER_PROJECT = None


def _user_project(path):
    from marine_sat_sim.application.project import load_project
    return load_project(Path(path))


def _record(d, user_path, req):
    from marine_sat_sim.drive_design import apply as da
    if d['drive'] == 'USER':
        p = _user_project(user_path)
        return dict(p.display['drive_design'])
    return da.design_record(KBMS, KBMS, PLE080, 1.25, req, source='PHASE-2 STUDIES (candidate)')


def _spec(d, user_path):
    from marine_sat_sim.drive_design import experiment as ex
    man = dict(COURSE) if d['man'] == 'COURSE' else None
    if d['base'] == 'user':
        p = _user_project(user_path)
        spec = ex.spec_from_project(p, d['T'])
        spec['wind_speed'] = d['V']; spec['wind_from_deg'] = d['frm']
        if d['sea'] != 'USER':
            spec['sea'] = d['sea']; spec['hs_m'] = None; spec['tp_s'] = None     # preset sea, user seed kept
        if man:
            spec['maneuver'] = man
        if d.get('seed') is not None:
            spec['seed'] = d['seed']
        return spec
    spec = ex.scenario_spec(d['sea'], d['V'], d['frm'], man, d['T'])
    if d.get('seed') is not None:
        spec['seed'] = d['seed']
    return spec


def _advanced_spec(d):
    from marine_sat_sim.advanced.mode import AdvancedSpec, NumericsSpec
    from marine_sat_sim.advanced.estimator import EstimatorSpec
    from marine_sat_sim.advanced.control import AxisControlSpec, DesignTargets
    est = EstimatorSpec(kind={'HCF': 'HISTORICAL_CF', 'AIDED': 'AIDED_CF', 'GT': 'GROUND_TRUTH_DIAGNOSTIC'}[d['est']])
    ctrl = {'HIST': None, 'TA': AxisControlSpec.travel_aware(), 'TA_DESIGN': AxisControlSpec.travel_aware(design=DesignTargets())}[d['ctrl']]
    ax = {}
    if d['drive'] == 'CAND':
        ax = dict(motor=dict(record_id=KBMS), drive=dict(library_bus=True), gear=dict(record_id=PLE080))   # ASSUMED library bus, never USER (RT6-01)
    if ctrl is not None:
        ax['controller'] = ctrl
    if d['enc']:
        ax['encoder'] = ENCODERS[d['enc']]
    num = {'AUTO': NumericsSpec(), 'ETD1': NumericsSpec(integrator='ETD1'), 'SUB2': NumericsSpec(integrator='SUBSTEP', substeps=2)}[d['num']]
    return AdvancedSpec(az=dict(ax), el=dict(ax), estimator=est, numerics=num)


def _run_mirrored(spec, record, adv, mutate):
    """Line-by-line copy of advanced/runner.run_spec_advanced with one optional instance substitution before
    apply_advanced (used only for the IMU parameter study). Returns (rows, project, meta, scenario)."""
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design.experiment import project_for_spec
    from marine_sat_sim.drive_design.apply import apply_to_scenario, configure
    from marine_sat_sim.engineering.importer import import_project
    from marine_sat_sim.advanced.mode import resolve, AdvancedSpec
    from marine_sat_sim.advanced.drivetrain import apply_advanced
    from marine_sat_sim.advanced.engine import engine_for
    from marine_sat_sim.advanced.runner import advanced_metadata
    p = project_for_spec(spec, record, None); scenario = build_scenario(p)
    if record:
        apply_to_scenario(scenario, record)
    if mutate is not None:
        mutate(scenario)
    resolved = resolve(adv if adv is not None else AdvancedSpec(), p.dt_s)
    apply_advanced(scenario, resolved, p.dt_s)
    try:
        config = configure(import_project(p), p)
    except Exception:
        config = None
    meta = advanced_metadata(scenario, resolved, config)
    meta['configuration'] = scenario.configuration()
    rows = engine_for(resolved, p.dt_s, p.duration_s, scenario._advanced_runtime).run(scenario)
    return rows, p, meta, scenario


def _imu_mutator(changes):
    def mutate(scenario):
        from marine_sat_sim.sensors.imu import IMU, IMUParameters
        prm = scenario.imu.parameters.model_dump(); prm.update(changes)
        scenario.imu = IMU(IMUParameters(**prm))
    return mutate


def _travel(spec_d, user_path, req):
    """Travel limits (lo, hi) per axis of the built scenario (independent of duration)."""
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design.experiment import project_for_spec
    from marine_sat_sim.advanced.control import axis_travel
    d = dict(spec_d, T=0.1)
    s = build_scenario(project_for_spec(_spec(d, user_path), _record(d, user_path, req), None))
    return [list(map(float, axis_travel(s, k))) for k in range(2)]


def execute(job):
    """Worker entry: run one descriptor, return (key, result dict). Exceptions are captured and labelled."""
    d, user_path, req = job['d'], job['user'], job['req']
    t0 = time.time()
    try:
        from marine_sat_sim.drive_design import experiment as ex
        spec = _spec(d, user_path); record = _record(d, user_path, req); adv = _advanced_spec(d)
        if d['imu']:
            rows, p, meta, _ = _run_mirrored(spec, record, adv, _imu_mutator(SENSOR_VARIANTS[d['imu']]))
            path = 'mirrored run_spec_advanced + IMU instance substitution (SYNTHETIC PARAMETRIC STUDY)'
        else:
            rows, p, meta = ex.run_spec_advanced(spec, record, adv)
            path = 'drive_design.experiment.run_spec_advanced'
        wall_run = time.time() - t0
        travel = _travel(d, user_path, req)
        res = metrics(rows, p, record, req, travel)
        adv_meta = meta.get('advanced', {})
        res.update(ok=True, descriptor=d, path=path, wall_s=time.time() - t0, wall_run_s=wall_run,
                   estimator_label=adv_meta.get('estimator_label'), controller_label=adv_meta.get('controller_label'),
                   per_axis=adv_meta.get('per_axis'), model_mode=meta.get('model_mode'), solver=meta.get('solver'),
                   controller_design={a: (adv_meta.get('rotor_binding', {}).get(a, {}) or {}).get('controller_design') for a in ('az', 'el')},
                   requirement_deg=req, platform=platform.platform(), python=platform.python_version())
        if d['est'] == 'GT':
            res['diagnostic_label'] = GT_LABEL
        if d['imu']:
            res['sensor_label'] = SYNTH_LABEL
        return key_of(d), res
    except Exception as e:                               # labelled, never silently guessed
        import traceback
        return key_of(d), dict(ok=False, descriptor=d, error=f'{type(e).__name__}: {e}', traceback=traceback.format_exc()[-3000:],
                               wall_s=time.time() - t0)


# ============================================================================ metrics (numbers only; verdict separately)
def _bore(az, el):
    import numpy as np
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)], -1)


def _ang(a, b):
    import numpy as np
    return np.degrees(np.arccos(np.clip(np.sum(a * b, -1), -1., 1.)))


def _st(x):
    import numpy as np
    x = np.abs(np.asarray(x, float)); x = x[np.isfinite(x)]
    if not len(x):
        return None
    return dict(rms=float(np.sqrt(np.mean(x ** 2))), p95=float(np.percentile(x, 95)), max=float(x.max()))


def metrics(rows, p, record, req, travel):
    import numpy as np
    from marine_sat_sim.drive_design.demand import SETTLE_S
    from marine_sat_sim.drive_design.experiment import evaluate_run
    from marine_sat_sim.drive_design.apply import capacity
    keys = set(rows[-1].keys())
    col = lambda k: np.array([float(r.get(k, np.nan)) for r in rows])
    flag = lambda k: col(k) > 0.5 if k in keys else np.zeros(len(rows), bool)
    t = col('time_s'); m = t >= SETTLE_S; dt = float(np.median(np.diff(t)))
    pe = col('pointing_error_deg')
    key_channels = ['pointing_error_deg', 'antenna_azimuth_rad', 'antenna_elevation_rad', 'az_motor_current_A', 'el_motor_current_A',
                    'az_joint_required_torque_Nm', 'el_joint_required_torque_Nm']
    nonfinite = [k for k in key_channels if k in keys and not np.isfinite(col(k)).all()]
    out = dict(samples=len(rows), duration_s=float(t[-1]), settle_s=SETTLE_S, nonfinite_channels=nonfinite)
    out['pointing_deg'] = _st(pe[m])
    sec = (p.display or {}).get('pointing_requirement_deg')
    out['in_requirement_fraction'] = float(np.mean(pe[m] <= req))
    out['secondary_requirement_deg'] = sec
    out['in_secondary_fraction'] = float(np.mean(pe[m] <= float(sec))) if sec else None
    out['in_1deg_fraction'] = float(np.mean(pe[m] <= 1.0))
    # estimator / command / actuator decomposition (boresight angles in pedestal axes)
    act = _bore(col('antenna_azimuth_rad'), col('antenna_elevation_rad'))
    tgt = _bore(col('target_azimuth_rad'), col('target_elevation_rad'))
    if 'az_commanded_joint_rad' in keys:
        valid = (col('az_command_valid') > .5) & (col('el_command_valid') > .5)
        caz = np.where(valid, col('az_commanded_joint_rad'), col('command_target_azimuth_rad'))
        cel = np.where(valid, col('el_commanded_joint_rad'), col('command_target_elevation_rad'))
        out['command_source'] = 'control hook commanded joint angle (az/el_commanded_joint_rad)'
    else:
        caz, cel = col('command_target_azimuth_rad'), col('command_target_elevation_rad')
        out['command_source'] = 'command_target_azimuth/elevation_rad (PID target of the historical tick)'
    cmd = _bore(caz, cel)
    if 'truth_command_azimuth_rad' in keys:
        ev = col('estimator_columns_valid') > .5 if 'estimator_columns_valid' in keys else np.ones(len(rows), bool)
        tru = _bore(col('truth_command_azimuth_rad'), col('truth_command_elevation_rad'))
        mm_ = m & ev
        out['command_error_deg'] = _st(_ang(cmd, tru)[mm_])
        out['geometry_error_deg'] = _st(_ang(tru, tgt)[mm_])       # truth-attitude command vs true LOS (command geometry)
        out['est_roll_error_deg'] = _st(np.degrees(col('attitude_error_roll_rad'))[mm_])
        out['est_pitch_error_deg'] = _st(np.degrees(col('attitude_error_pitch_rad'))[mm_])
        taz, tel = col('truth_command_azimuth_rad'), col('truth_command_elevation_rad')
        (alo, ahi), (elo, ehi) = travel
        out['truth_command_min_margin_deg'] = dict(az=float(np.degrees(np.min(np.minimum(taz[ev] - alo, ahi - taz[ev])))),
                                                   el=float(np.degrees(np.min(np.minimum(tel[ev] - elo, ehi - tel[ev])))))
        out['truth_command_az_range_deg'] = [float(np.degrees(taz[ev].min())), float(np.degrees(taz[ev].max()))]
    out['actuator_error_deg'] = _st(_ang(act, cmd)[m])
    out['commanded_az_range_deg'] = [float(np.degrees(np.nanmin(caz))), float(np.degrees(np.nanmax(caz)))]
    jumps = np.flatnonzero(np.abs(np.diff(caz)) > math.pi)
    out['command_az_wraps'] = dict(count=int(len(jumps)), first_s=float(t[jumps[0] + 1]) if len(jumps) else None)
    # saturation / limits / travel
    sat = flag('az_current_limit_active') | flag('el_current_limit_active') | flag('az_voltage_saturated') | flag('el_voltage_saturated')
    out['saturation_fraction'] = float(np.mean(sat)); out['saturation_fraction_after_settle'] = float(np.mean(sat[m]))
    nlast = max(1, int(round(LATCH_WINDOW_S / dt)))
    (alo, ahi), (elo, ehi) = travel
    az, el = col('antenna_azimuth_rad'), col('antenna_elevation_rad')
    out['travel_limits_deg'] = dict(az=[math.degrees(alo), math.degrees(ahi)], el=[math.degrees(elo), math.degrees(ehi)])
    out['min_travel_margin_deg'] = dict(az=float(np.degrees(np.min(np.minimum(az - alo, ahi - az)))),
                                        el=float(np.degrees(np.min(np.minimum(el - elo, ehi - el)))))
    cap = capacity(p)
    axes = {}
    for a in ('az', 'el'):
        cl, vs = flag(f'{a}_current_limit_active'), flag(f'{a}_voltage_saturated')
        hit = flag(f'{a}_limit_hit'); rise = np.flatnonzero(hit & ~np.r_[False, hit[:-1]])
        cur = col(f'{a}_motor_current_A'); req_t = col(f'{a}_joint_required_torque_Nm')
        dist = col(f'{a}_wind_torque_Nm') + col(f'{a}_gravity_torque_Nm') + col(f'{a}_base_disturbance_torque_Nm')
        first_cl = np.flatnonzero(cl & m)
        axes[a] = dict(current_limit_fraction=float(np.mean(cl)), voltage_saturated_fraction=float(np.mean(vs)),
                       speed_exceeded_fraction=float(np.mean(flag(f'{a}_speed_exceeded'))),
                       speed_limit_fraction=float(np.mean(flag(f'{a}_speed_limit_active'))),
                       current_rms_A=float(np.sqrt(np.mean(cur[m] ** 2))), current_peak_A=float(np.max(np.abs(cur))),
                       required_torque_rms_Nm=float(np.sqrt(np.mean(req_t[m] ** 2))), required_torque_peak_Nm=float(np.max(np.abs(req_t[m]))),
                       disturbance_peak_Nm=float(np.max(np.abs(dist[m]))), wind_mean_Nm=float(np.mean(col(f'{a}_wind_torque_Nm')[m])),
                       available_continuous_Nm=float(cap[f'{a}_available_Nm']), current_limit_A=float(cap[f'{a}_current_limit_A']),
                       limit_events_s=[round(float(t[i]), 3) for i in rise][:20], limit_event_count=int(len(rise)),
                       first_current_limit_after_settle_s=float(t[first_cl[0]]) if len(first_cl) else None,
                       latched_current_limit=bool(np.mean(cl[-nlast:]) >= 0.9))
    out['axes'] = axes
    out['limit_event_count'] = sum(v['limit_event_count'] for v in axes.values())
    out['lock_lost'] = bool(out['limit_event_count'] > 0 or any(v['latched_current_limit'] for v in axes.values()))
    above = np.flatnonzero(m & (pe > req))
    out['first_pointing_above_req_s'] = float(t[above[0]]) if len(above) else None
    # windowed RMS (long-duration growth)
    win = []
    for w0 in np.arange(0., t[-1] - 1e-9, WINDOW_S):
        sel = (t >= w0) & (t < w0 + WINDOW_S) & m
        if sel.any():
            win.append(dict(t0=float(w0), pointing_rms=float(np.sqrt(np.mean(pe[sel] ** 2)))))
    out['windows'] = win
    # project drive evaluation (drive_design.sizing via evaluate_run; design margin from the record)
    try:
        er = evaluate_run(rows, p, record, design_margin=float((record or {}).get('design_margin', 1.0)))
        out['drive_evaluation'] = {a: {k: er['evaluation'][a].get(k) for k in ('result', 'required_peak_Nm', 'required_rms_Nm', 'available_continuous_Nm',
                                                                              'available_peak_Nm', 'torque_margin', 'peak_margin', 'current_margin',
                                                                              'speed_margin', 'rms_margin', 'reasons', 'motor_name', 'gearbox_name')}
                                   for a in ('az', 'el')}
        out['drive_ratio_source'] = er.get('ratio_source')
    except Exception as e:
        out['drive_evaluation'] = None; out['drive_evaluation_error'] = f'{type(e).__name__}: {e}'
    return out


# ============================================================================ verdict + failure category (ASSUMED rules, labelled)
VERDICT_RULE = ('ASSUMED VERDICT RULE. f = fraction of samples with t ≥ settle (drive_design.demand.SETTLE_S) and pointing error ≤ requirement. '
                'FAIL: non-finite values, any travel-limit contact, latched current limit, drive evaluation FAIL (drive_design.sizing: a margin < 1), '
                f'saturation ≥ {SATURATION_FAIL:.0%} (project rule), or f < {MARGINAL_FRACTION:.0%}. '
                'UNVERIFIED: not FAIL, but the drive evaluation is UNVERIFIED (UNKNOWN product rating) — never PASS. '
                f'MARGINAL: not FAIL/UNVERIFIED and ({MARGINAL_FRACTION:.0%} ≤ f < {PASS_FRACTION:.0%}, or 0 < saturation < {SATURATION_FAIL:.0%}, '
                'or drive evaluation MARGINAL (1 ≤ margin < design margin)). '
                f'PASS: f ≥ {PASS_FRACTION:.0%}, no saturation, no limit contact, drive evaluation PASS. '
                'NOT interchangeable with the DRIVE DESIGN panel verdict (drive_design.experiment.tracking_verdict: MET only if EVERY sample '
                't ≥ settle is within the requirement, i.e. 100 %) nor with the THRESHOLD tables (99 % after 2 s); same settle window SETTLE_S as the panel.')
CATEGORY_RULE = ('FAILURE CATEGORY (evidence from the run itself; confirmed by counterfactuals in §38/§39 for representative cases). '
                 'NUMERICAL: non-finite channel. KINEMATIC LIMIT: the truth-attitude command leaves the travel. '
                 'ESTIMATOR (primary) if the commanded AZ wrapped across ±180° or the command error exceeded the truth-command travel margin '
                 'while the external disturbance (wind+gravity+base) stayed below the available continuous torque; '
                 'otherwise capacity categories from the drive evaluation / flags: CURRENT (current limit engaged and torque margin < 1 '
                 'or disturbance ≥ capacity), CONTINUOUS TORQUE (torque margin < 1 without current-limit engagement), PEAK TORQUE (peak margin < 1), '
                 'SPEED (voltage saturation / speed margin < 1). TRAVEL LIMIT: limit contact with none of the above. '
                 f'Without saturation or limits, a single run names ESTIMATOR only if command error RMS ≥ {SINGLE_RUN_DOMINANCE:g}× actuator error RMS, '
                 f'TRACKING (controller/actuator bandwidth; not in the §23 list, reported as such) only if actuator ≥ {SINGLE_RUN_DOMINANCE:g}× command '
                 f'(ASSUMED dominance ratio), otherwise "{JOINT_SINGLE}" — the two errors are correlated through the same wave motion, so a small '
                 'RMS difference does not attribute anything. Where a 2×2 counterfactual exists (estimator: AIDED_CF vs GROUND_TRUTH_DIAGNOSTIC × '
                 'controller: historical PID vs TRAVEL_AWARE + design_axis) it overrides the single-run category: a factor is material when removing it '
                 f'cuts pointing RMS by ≥ {CF_MATERIALITY:.0%} of the base (ASSUMED); both material -> {JOINT_CF}. UNKNOWN PRODUCT DATA: drive evaluation UNVERIFIED.')
_ORDER = {'PASS': 0, 'MARGINAL': 1, 'UNVERIFIED': 2, 'FAIL': 3}


def verdict(r):
    """(verdict, primary category, secondary list, evidence dict)."""
    if not r.get('ok'):
        return 'UNVERIFIED', 'NUMERICAL' if 'nan' in r.get('error', '').lower() else 'RUN ERROR', [], dict(error=r.get('error'))
    f = r['in_requirement_fraction']; sat = r['saturation_fraction_after_settle']
    ev_d = r.get('drive_evaluation') or {}
    drive_res = max((ev_d[a]['result'] for a in ev_d), key=lambda x: _ORDER.get(x, 2)) if ev_d else 'UNVERIFIED'
    margins = {a: {k: ev_d[a].get(k) for k in ('torque_margin', 'peak_margin', 'current_margin', 'speed_margin')} for a in ev_d}
    axes = r['axes']
    dist_over = any(axes[a]['disturbance_peak_Nm'] >= axes[a]['available_continuous_Nm'] for a in axes)
    cl_any = any(axes[a]['current_limit_fraction'] > 0 for a in axes)
    vs_any = any(axes[a]['voltage_saturated_fraction'] > 0 or axes[a]['speed_limit_fraction'] > 0 for a in axes)
    cmd = (r.get('command_error_deg') or {}); tmm = r.get('truth_command_min_margin_deg') or {}
    cmd_into_stop = bool(tmm) and cmd.get('max', 0.) > min(tmm.values())
    wraps = r['command_az_wraps']['count'] > 0
    evidence = dict(f_in_req=f, saturation=sat, drive_result=drive_res, margins=margins, disturbance_exceeds_capacity=dist_over,
                    current_limit_engaged=cl_any, voltage_or_speed_limit=vs_any, command_az_wraps=r['command_az_wraps'],
                    command_error_max_deg=cmd.get('max'), truth_command_min_margin_deg=tmm, limit_events=r['limit_event_count'],
                    lock_lost=r['lock_lost'])
    cats = []
    if r['nonfinite_channels']:
        cats.append('NUMERICAL')
    if tmm and min(tmm.values()) < 0:
        cats.append('KINEMATIC LIMIT')
    capacity_cats = []
    for a, mg in margins.items():
        if mg.get('torque_margin') is not None and mg['torque_margin'] < 1:
            capacity_cats.append('CURRENT' if axes[a]['current_limit_fraction'] > 0 else 'CONTINUOUS TORQUE')
        if mg.get('peak_margin') is not None and mg['peak_margin'] < 1:
            capacity_cats.append('PEAK TORQUE')
        if mg.get('current_margin') is not None and mg['current_margin'] < 1:
            capacity_cats.append('CURRENT')
        if mg.get('speed_margin') is not None and mg['speed_margin'] < 1:
            capacity_cats.append('SPEED')
    if dist_over and cl_any:
        capacity_cats.append('CURRENT')
    if vs_any:
        capacity_cats.append('SPEED')
    if (wraps or cmd_into_stop) and not dist_over:
        cats.append('ESTIMATOR')
    cats += capacity_cats
    if r['limit_event_count'] > 0:
        cats.append('TRAVEL LIMIT')
    if not cats and f < PASS_FRACTION:
        ce, ae = (cmd.get('rms') or 0.), (r.get('actuator_error_deg') or {}).get('rms', 0.)
        cats.append(single_run_attribution(ce, ae))
        evidence['single_run_attribution'] = dict(command_rms_deg=ce, actuator_rms_deg=ae, dominance_ratio=SINGLE_RUN_DOMINANCE)
    if drive_res == 'UNVERIFIED':
        cats.append('UNKNOWN PRODUCT DATA')
    cats = list(dict.fromkeys(cats))
    hard = bool(r['nonfinite_channels']) or r['limit_event_count'] > 0 or r['lock_lost'] or drive_res == 'FAIL' or sat >= SATURATION_FAIL or f < MARGINAL_FRACTION
    if hard:
        v = 'FAIL'
    elif drive_res == 'UNVERIFIED':
        v = 'UNVERIFIED'
    elif f < PASS_FRACTION or sat > 0 or drive_res == 'MARGINAL':
        v = 'MARGINAL'
    else:
        v = 'PASS'
    if v == 'UNVERIFIED':
        primary = 'UNKNOWN PRODUCT DATA'
    elif v == 'PASS':
        primary = '—'
    else:
        primary = next((c for c in cats if c != 'UNKNOWN PRODUCT DATA'), cats[0] if cats else 'UNKNOWN')
    return v, primary, [c for c in cats if c != primary], evidence


def single_run_attribution(command_rms, actuator_rms):
    """ESTIMATOR / TRACKING only when one error component dominates by SINGLE_RUN_DOMINANCE (ASSUMED), else JOINT (unresolved)."""
    if command_rms >= SINGLE_RUN_DOMINANCE * actuator_rms and command_rms > 0:
        return 'ESTIMATOR'
    if actuator_rms >= SINGLE_RUN_DOMINANCE * command_rms and actuator_rms > 0:
        return 'TRACKING'
    return JOINT_SINGLE


def counterfactual_attribution(base, est_cf, ctrl_cf, both_cf):
    """2×2 counterfactual attribution (review S1-1). base = (AIDED_CF, historical PID); est_cf = estimator error removed
    (GROUND_TRUTH_DIAGNOSTIC, same controller); ctrl_cf = controller redesigned (TRAVEL_AWARE + design_axis, same estimator);
    both_cf = both. Deltas are relative reductions of pointing RMS; material if ≥ CF_MATERIALITY (ASSUMED). Returns a dict with
    the category, the deltas, the interaction term and whether the requirement is met even with both factors removed."""
    rms = lambda r: (r or {}).get('pointing_deg', {}).get('rms') if r and r.get('ok') else None
    b, e, c, bc = rms(base), rms(est_cf), rms(ctrl_cf), rms(both_cf)
    if None in (b, e, c) or not b:
        return dict(category='NOT RUN', note='a counterfactual cell is missing or failed')
    de, dc = (b - e) / b, (b - c) / b
    em, cm = de >= CF_MATERIALITY, dc >= CF_MATERIALITY
    cat = JOINT_CF if (em and cm) else 'ESTIMATOR' if em else 'TRACKING' if cm else 'UNATTRIBUTED (no material counterfactual delta)'
    out = dict(category=cat, materiality=CF_MATERIALITY, base_rms_deg=b, estimator_removed_rms_deg=e, controller_redesigned_rms_deg=c,
               both_rms_deg=bc, delta_estimator=de, delta_controller=dc, estimator_material=em, controller_material=cm,
               estimator_note='estimator delta = AIDED_CF error removed by the GROUND_TRUTH_DIAGNOSTIC counterfactual (DIAGNOSTIC ONLY — NOT A SENSOR); '
                              'it depends on the ASSUMED aid error eps = 0.10 and on the idealised aid (review Q3: +32 % command error at 100 ms aid latency)')
    if bc is not None:
        out['delta_both'] = (b - bc) / b
        out['interaction_deg'] = (b - bc) - (b - e) - (b - c)        # > 0: super-additive (correlated errors)
        vb = verdict(both_cf)
        out['both_verdict'] = vb[0]; out['both_in_requirement_fraction'] = both_cf.get('in_requirement_fraction')
        out['requirement_met_with_both_removed'] = vb[0] == 'PASS'
    return out


# ============================================================================ execution (pool + cache)
class Runner:
    def __init__(self, out, user, req, jobs):
        self.out = Path(out); self.cache = self.out / 'cache'; self.cache.mkdir(parents=True, exist_ok=True)
        self.user, self.req, self.jobs = user, req, jobs

    def path(self, d):
        return self.cache / f'{key_of(d)}.json'

    def get(self, d):
        p = self.path(d)
        return json.loads(p.read_text()) if p.exists() else None

    def ensure(self, descs):
        todo, seen = [], set()
        for d in descs:
            k = key_of(d)
            if k in seen or self.path(d).exists():
                continue
            if d['base'] == 'user' or d['drive'] == 'USER':
                if not self.user:
                    raise SystemExit(f'{short(d)} needs --user-project')
            seen.add(k); todo.append(d)
        todo.sort(key=lambda d: -d['T'])               # longest first (load balance)
        if not todo:
            return
        print(f'[runs] {len(todo)} new runs ({sum(d["T"] for d in todo):.0f} simulated s), jobs={self.jobs}', flush=True)
        jobs = [dict(d=d, user=self.user, req=self.req) for d in todo]
        t0 = time.time()
        if self.jobs > 1:
            import multiprocessing as mp
            with mp.get_context('spawn').Pool(self.jobs, maxtasksperchild=4) as pool:
                for i, (k, res) in enumerate(pool.imap_unordered(execute, jobs), 1):
                    self._store(k, res, i, len(jobs), t0)
        else:
            for i, j in enumerate(jobs, 1):
                k, res = execute(j); self._store(k, res, i, len(jobs), t0)

    def _store(self, k, res, i, n, t0):
        (self.cache / f'{k}.json').write_text(json.dumps(res, indent=1, default=str))
        tag = 'ok' if res.get('ok') else 'ERROR ' + res.get('error', '')[:200]
        print(f'[runs] {i}/{n} {short(res["descriptor"])} {res["wall_s"]:.0f} s wall ({time.time()-t0:.0f} s elapsed) {tag}', flush=True)


# ============================================================================ formatting helpers
def f3(s, k='rms'):
    return '—' if not s else f'{s[k]:.3f}'


def trio(s):
    return '—' if not s else f"{s['rms']:.3f} / {s['p95']:.3f} / {s['max']:.3f}"


def row_summary(label, d, r):
    v, cat, sec, ev = verdict(r) if r else ('NOT RUN', '—', [], {})
    if not r or not r.get('ok'):
        return dict(label=label, run=short(d), verdict=v, category=cat, error=(r or {}).get('error'))
    ax = r['axes']
    return dict(label=label, run=short(d), verdict=v, category=cat, secondary=sec,
                pointing=r['pointing_deg'], in_req=r['in_requirement_fraction'], in_secondary=r['in_secondary_fraction'],
                est_roll=r.get('est_roll_error_deg'), est_pitch=r.get('est_pitch_error_deg'), command=r.get('command_error_deg'),
                actuator=r.get('actuator_error_deg'), geometry=r.get('geometry_error_deg'), saturation_pct=100 * r['saturation_fraction'],
                min_margin=r['min_travel_margin_deg'], limit_events={a: ax[a]['limit_events_s'] for a in ax},
                current_rms_A={a: ax[a]['current_rms_A'] for a in ax}, current_peak_A={a: ax[a]['current_peak_A'] for a in ax},
                torque_peak_Nm={a: ax[a]['required_torque_peak_Nm'] for a in ax}, torque_rms_Nm={a: ax[a]['required_torque_rms_Nm'] for a in ax},
                available_Nm={a: ax[a]['available_continuous_Nm'] for a in ax},
                drive_result={a: (r.get('drive_evaluation') or {}).get(a, {}).get('result') for a in ax},
                torque_margin={a: (r.get('drive_evaluation') or {}).get(a, {}).get('torque_margin') for a in ax},
                wraps=r['command_az_wraps'], lock_lost=r['lock_lost'], wall_s=r['wall_s'], windows=r.get('windows'),
                estimator=r.get('estimator_label'), controller=r.get('controller_label'), evidence=ev)


def md_table(rows, cols):
    head = '| ' + ' | '.join(c[0] for c in cols) + ' |\n|' + '---|' * len(cols) + '\n'
    return head + ''.join('| ' + ' | '.join(str(c[1](r)) for c in cols) + ' |\n' for r in rows)


def mg(d):
    return '—' if not d else ' / '.join(f'{d[a]:.1f}' for a in ('az', 'el'))


def ev_s(d):
    return '; '.join(f"{a.upper()} {','.join(str(x) for x in v[:4])}{'…' if len(v) > 4 else ''}" for a, v in d.items() if v) or 'none'


STD_COLS = [('case', lambda r: r['label']), ('verdict', lambda r: r['verdict']), ('category', lambda r: r['category']),
            ('pointing rms/p95/max °', lambda r: trio(r.get('pointing'))), ('in req', lambda r: f"{100*r['in_req']:.1f} %" if 'in_req' in r else '—'),
            ('est roll/pitch rms °', lambda r: f"{f3(r.get('est_roll'))} / {f3(r.get('est_pitch'))}" if 'in_req' in r else '—'),
            ('command err rms/max °', lambda r: f"{f3(r.get('command'))} / {f3(r.get('command'), 'max')}" if 'in_req' in r else '—'),
            ('actuator err rms/max °', lambda r: f"{f3(r.get('actuator'))} / {f3(r.get('actuator'), 'max')}" if 'in_req' in r else '—'),
            ('sat %', lambda r: f"{r['saturation_pct']:.2f}" if 'in_req' in r else '—'),
            ('min margin AZ/EL °', lambda r: mg(r.get('min_margin'))), ('limit events (s)', lambda r: ev_s(r['limit_events']) if 'in_req' in r else '—'),
            ('wall s', lambda r: f"{r['wall_s']:.0f}" if 'wall_s' in r else '—')]


def write(out, name, payload, md):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    (out / f'{name}.json').write_text(json.dumps(payload, indent=1, default=str))
    (out / f'{name}.md').write_text(md)
    print(f'[study] wrote {out / name}.json / .md', flush=True)


# ============================================================================ studies
def T(a, quick, long=False):
    """Duration policy (§24): screening 20 s, confirmation 60 s, 120 s selectively. --quick: 60 -> 20, 120 -> None (skipped)."""
    if not quick:
        return a
    return None if a >= 120 else min(a, 20.)


def study_counterfactual(R, a):
    cases = []
    for scen, sea, man, dur in (('HIGHEST + 20 m/s FROM 225°, straight', 'HIGHEST', 'STRAIGHT', 60.),
                                ('ROUGH + 20 m/s FROM 225°, course change 70→110°', 'ROUGH', 'COURSE', 120.)):
        Td = T(dur, a.quick)
        if Td is None:
            continue
        b = dict(base='new', sea=sea, V=20., frm=225., man=man, T=Td)
        cases += [(scen, 'A previous estimator + previous drive', desc(**b, drive='PREV', est='HCF')),
                  (scen, f'B ground truth ({GT_LABEL}) + previous drive', desc(**b, drive='PREV', est='GT')),
                  (scen, 'C AIDED_CF + previous drive', desc(**b, drive='PREV', est='AIDED')),
                  (scen, 'D AIDED_CF + candidate drive (executable)', desc(**b, drive='CAND', est='AIDED')),
                  (scen, 'E AIDED_CF + candidate drive + per-axis designed controller (design_axis, travel-aware)', desc(**b, drive='CAND', est='AIDED', ctrl='TA_DESIGN'))]
    R.ensure([c[2] for c in cases])
    res = [dict(scenario=s, **row_summary(l, d, R.get(d))) for s, l, d in cases]
    md = ['# §38 Counterfactuals A–E on the previous long-duration failure\n', f'{LABEL_VALIDATION}. Requirement {R.req}° (USER). '
          f'Drives: PREV = {DRIVE_TEXT["PREV"]}; CAND = {DRIVE_TEXT["CAND"]}. Ground truth is {GT_LABEL}.\n',
          'Errors are boresight angles: command = commanded vs truth-attitude command; actuator = actual vs commanded; t ≥ settle.\n']
    for s in dict.fromkeys(r['scenario'] for r in res):
        md.append(f'\n## {s}\n\n' + md_table([r for r in res if r['scenario'] == s], STD_COLS))
        md.append('\nTorque/current (peak AZ/EL): ' + '; '.join(
            f"{r['label'][:1]}: τ {mg(r.get('torque_peak_Nm'))} N m (avail {mg(r.get('available_Nm'))}), I {mg(r.get('current_peak_A'))} A, AZ wraps {r['wraps']['count'] if 'wraps' in r else '—'}"
            for r in res if r['scenario'] == s) + '\n')
    md.append('\n' + VERDICT_RULE + '\n\n' + CATEGORY_RULE + '\n')
    write(a.out, 'counterfactual', dict(cases=res, verdict_rule=VERDICT_RULE, category_rule=CATEGORY_RULE), ''.join(md))
    return res


def study_isolation(R, a):
    groups = []
    T60 = T(60., a.quick)
    hb = dict(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=T60)
    groups.append(('HIGHEST + 20 m/s, %gs — vary ONLY the drivetrain (AIDED_CF, HISTORICAL_PID record gains)' % T60,
                   [('USER drive', desc(**hb, drive='USER', est='AIDED')), ('PREV drive', desc(**hb, drive='PREV', est='AIDED')),
                    ('CAND drive', desc(**hb, drive='CAND', est='AIDED'))]))
    groups.append(('HIGHEST + 20 m/s, %gs — vary ONLY the controller (PREV drive, HISTORICAL_CF)' % T60,
                   [(CTRL_TEXT[c], desc(**hb, drive='PREV', est='HCF', ctrl=c)) for c in ('HIST', 'TA', 'TA_DESIGN')]))
    groups.append(('HIGHEST + 20 m/s, %gs — vary ONLY the estimator (PREV drive, HISTORICAL_PID)' % T60,
                   [(EST_TEXT[e], desc(**hb, drive='PREV', est=e)) for e in ('HCF', 'AIDED', 'GT')]))
    ub = dict(base='user', sea='USER', V=15., frm=225., man='STRAIGHT', T=20.)
    groups.append(('USER scenario (MODERATE Hs1 Tp7 seed 42) 15 m/s FROM 225°, 20 s — vary ONLY the drivetrain (HISTORICAL_CF, HISTORICAL_PID)',
                   [(DRIVE_TEXT[k][:40], desc(**ub, drive=k, est='HCF')) for k in ('USER', 'PREV', 'CAND')]))
    groups.append(('USER scenario 15 m/s, 20 s — vary ONLY the controller (USER drive, HISTORICAL_CF)',
                   [(CTRL_TEXT[c], desc(**ub, drive='USER', est='HCF', ctrl=c)) for c in ('HIST', 'TA', 'TA_DESIGN')]))
    groups.append(('USER scenario 15 m/s, 20 s — vary ONLY the estimator (USER drive, HISTORICAL_PID)',
                   [(EST_TEXT[e], desc(**ub, drive='USER', est=e)) for e in ('HCF', 'AIDED', 'GT')]))
    u14 = dict(ub, V=14., T=T60)
    groups.append(('USER scenario 14 m/s, %gs — vary ONLY the estimator (USER drive, HISTORICAL_PID)' % T60,
                   [(EST_TEXT[e], desc(**u14, drive='USER', est=e)) for e in ('HCF', 'AIDED', 'GT')]))
    R.ensure([d for _, g in groups for _, d in g])
    res, md = [], ['# §39 Isolation triples (one factor varied at a time)\n', f'{LABEL_VALIDATION}. Requirement {R.req}°.\n']
    for title, g in groups:
        rows = [row_summary(l, d, R.get(d)) for l, d in g]
        res.append(dict(group=title, rows=rows))
        md.append(f'\n## {title}\n\n' + md_table(rows, STD_COLS + [('torque peak AZ/EL N m (avail)', lambda r: f"{mg(r.get('torque_peak_Nm'))} ({mg(r.get('available_Nm'))})")]))
    write(a.out, 'isolation', dict(groups=res, verdict_rule=VERDICT_RULE), ''.join(md))
    return res


def envelope_descs(a):
    dirs = [0., 45., 90., 135., 180., 225., 270., 315.]
    speeds = [14., 15., 20.]
    designs = {'USER': dict(drive='USER', est='HCF'), 'CAND': dict(drive='CAND', est='AIDED')}
    out = []
    s1_dirs = [0., 90., 225., 270.] if a.quick else dirs
    for dn, dd in designs.items():
        for fr in s1_dirs:
            for V in speeds:
                out.append(('S1 screen', dn, desc(base='user', sea='USER', V=V, frm=fr, man='STRAIGHT', T=20., **dd)))
        if not a.quick:
            for fr in (0., 225., 270.):
                for V in speeds:
                    out.append(('S2 maneuver', dn, desc(base='user', sea='USER', V=V, frm=fr, man='COURSE', T=20., **dd)))
            for man in ('STRAIGHT', 'COURSE'):
                for fr in (0., 225.):
                    for V in (14., 20.):
                        out.append(('S3 sea', dn, desc(base='user', sea='HIGHEST', V=V, frm=fr, man=man, T=20., **dd)))
    T60 = T(60., a.quick)
    if not a.quick:
        out += [('L confirm', 'USER', desc(base='user', sea='USER', V=14., frm=225., man='STRAIGHT', T=T60, **designs['USER'])),
                ('L confirm', 'CAND', desc(base='user', sea='USER', V=20., frm=0., man='STRAIGHT', T=T60, **designs['CAND'])),
                ('L confirm', 'CAND', desc(base='user', sea='HIGHEST', V=20., frm=0., man='COURSE', T=T60, **designs['CAND']))]
    return out


def study_envelope(R, a):
    items = envelope_descs(a)
    R.ensure([d for _, _, d in items])
    rows = []
    for stage, dn, d in items:
        r = R.get(d); s = row_summary(f'{dn}', d, r)
        s.update(stage=stage, design=dn, sea=d['sea'] if d['sea'] != 'USER' else 'MODERATE (user Hs1 Tp7)', V=d['V'], frm=d['frm'], man=d['man'], T=d['T'])
        rows.append(s)
    cols = [('stage', lambda r: r['stage']), ('design', lambda r: r['design']), ('sea', lambda r: r['sea']), ('maneuver', lambda r: r['man']),
            ('V m/s', lambda r: f"{r['V']:g}"), ('FROM °', lambda r: f"{r['frm']:g}"), ('T s', lambda r: f"{r['T']:g}"),
            ('RMS °', lambda r: f3(r.get('pointing'))), ('peak °', lambda r: f3(r.get('pointing'), 'max')),
            ('in req', lambda r: f"{100*r['in_req']:.0f} %" if 'in_req' in r else '—'),
            ('in 2°', lambda r: f"{100*r['in_secondary']:.0f} %" if r.get('in_secondary') is not None else '—'),
            ('sat %', lambda r: f"{r['saturation_pct']:.1f}" if 'in_req' in r else '—'), ('min margin AZ/EL °', lambda r: mg(r.get('min_margin'))),
            ('τ margin AZ/EL', lambda r: ' / '.join('—' if r.get('torque_margin', {}).get(x) is None else f"{r['torque_margin'][x]:.2f}" for x in ('az', 'el')) if 'in_req' in r else '—'),
            ('verdict', lambda r: r['verdict']), ('mechanism', lambda r: r['category'] + (f" (+{', '.join(r['secondary'])})" if r.get('secondary') else '')),
            ('wall s', lambda r: f"{r['wall_s']:.0f}" if 'wall_s' in r else '—')]
    md = ['# §23 / addendum §12–§13 TRACKING OPERATING ENVELOPE\n',
          f'{LABEL_VALIDATION}. Criterion: {R.req}° (USER GUI setting); "in 2°" = project-file value. Designs: USER = {DRIVE_TEXT["USER"]} with HISTORICAL_CF '
          f'(as the user runs it); CAND = {DRIVE_TEXT["CAND"]} with AIDED_CF.\n',
          'Structure: S1 screen (user sea, straight, 8 directions × 14/15/20 m/s, 20 s); S2 maneuver (course change, 3 directions); '
          'S3 sea (HIGHEST preset, user seed, 2 directions × 2 speeds × 2 maneuvers); L = 60 s confirmations of representative/worst cases.\n\n',
          md_table(rows, cols), '\n', VERDICT_RULE, '\n\n', CATEGORY_RULE, '\n']
    # Vcrit(direction) from S1 (tracking loss = lock lost)
    vc = {}
    for dn in ('USER', 'CAND'):
        for fr in sorted({r['frm'] for r in rows if r['stage'] == 'S1 screen'}):
            sel = sorted([r for r in rows if r['stage'] == 'S1 screen' and r['design'] == dn and r['frm'] == fr], key=lambda r: r['V'])
            lost = [r['V'] for r in sel if r.get('lock_lost')]; held = [r['V'] for r in sel if 'lock_lost' in r and not r['lock_lost']]
            vc[f'{dn}@{fr:g}'] = dict(held=held, lost=lost, bracket=(f'{max([v for v in held if v < min(lost)], default=None)}–{min(lost)}' if lost else f'> {max(held, default=0):g} (in tested set)'))
    md.append('\n## Tracking-loss bracket per direction (S1, 20 s, lock lost = travel-limit contact or latched current limit)\n\n' +
              md_table([dict(k=k, **v) for k, v in vc.items()], [('design@FROM', lambda r: r['k']), ('held at', lambda r: r['held']),
                                                                  ('lost at', lambda r: r['lost']), ('bracket m/s', lambda r: r['bracket'])]))
    write(a.out, 'envelope', dict(rows=rows, vcrit_brackets=vc, verdict_rule=VERDICT_RULE, category_rule=CATEGORY_RULE), ''.join(md))
    return rows


def study_budget(R, a):
    T60 = T(60., a.quick)
    hb = dict(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=T60)
    ub = dict(base='user', sea='USER', V=14., frm=225., man='STRAIGHT', T=20.)
    scen = [('B1 HIGHEST + 20 m/s, %gs, CANDIDATE config (CAND drive, AIDED_CF)' % T60, dict(hb, drive='CAND'), 'AIDED', True),
            ('B2 USER scenario 14 m/s, 20 s, CANDIDATE config (CAND drive, AIDED_CF)', dict(ub, drive='CAND'), 'AIDED', True),
            ('B3 USER scenario 14 m/s, 20 s, USER design as run (USER drive, HISTORICAL_CF)', dict(ub, drive='USER'), 'HCF', False)]
    plan = []
    for title, b, est, exec_drive in scen:
        v = {'base': desc(**b, est=est), 'truth attitude (GT)': desc(**b, est='GT'), 'IMU noise off': desc(**b, est=est, imu='imu_noise_off'),
             'plant dt/2 (SUBSTEP n=2)': desc(**b, est=est, num='SUB2')}
        if est == 'HCF':
            v['AIDED_CF'] = desc(**b, est='AIDED')
        else:
            v['HISTORICAL_CF'] = desc(**b, est='HCF')
        if exec_drive:
            v['ETD1 electrical (CURRENT_CLAMP)'] = desc(**b, est=est, num='ETD1')
        plan.append((title, v))
    R.ensure([d for _, v in plan for d in v.values()])
    out, md = [], ['# §25 Pointing-error budget (counterfactual deltas — NOT additive)\n',
                   f'{LABEL_VALIDATION}. Each contribution is the change of the pointing metric when ONE element is made ideal or altered in the '
                   'real run; contributions are coupled (e.g. a wrong command changes the wind load), so they are not summed. '
                   f'Ground truth = {GT_LABEL}. Sensor deltas: {SYNTH_LABEL} (instance IMU substitution).\n']
    for title, v in plan:
        base = R.get(v['base']); rows = {k: R.get(d) for k, d in v.items()}
        def pr(r, k='rms'):
            return (r or {}).get('pointing_deg', {}).get(k) if r and r.get('ok') else None
        b = pr(base)
        lines = []
        for k, r in rows.items():
            if not r or not r.get('ok'):
                lines.append(dict(item=k, rms=None, p95=None, max=None, delta=None, note=(r or {}).get('error'))); continue
            lines.append(dict(item=k, rms=pr(r), p95=pr(r, 'p95'), max=pr(r, 'max'), delta=(pr(r) - b) if b is not None else None,
                              command=f3(r.get('command_error_deg')), actuator=f3(r.get('actuator_error_deg')), geometry=f3(r.get('geometry_error_deg')),
                              est=f"{f3(r.get('est_roll_error_deg'))}/{f3(r.get('est_pitch_error_deg'))}",
                              margin=mg(r['min_travel_margin_deg']), limits=r['limit_event_count'], sat=100 * r['saturation_fraction'], wall=r['wall_s']))
        contrib = {}
        if base and base.get('ok'):
            gt = rows.get('truth attitude (GT)')
            contrib['attitude estimation (base − GT, pointing RMS °)'] = (b - pr(gt)) if gt and gt.get('ok') else None
            contrib['command error RMS ° (in base)'] = (base.get('command_error_deg') or {}).get('rms')
            contrib['command geometry RMS ° (truth command vs true LOS)'] = (base.get('geometry_error_deg') or {}).get('rms')
            contrib['actuator tracking RMS ° (GT run pointing = tracking only)'] = pr(gt) if gt and gt.get('ok') else None
            contrib['actuator error RMS ° (in base)'] = (base.get('actuator_error_deg') or {}).get('rms')
            contrib['mechanical limit (limit events in base; min travel margin AZ/EL °)'] = f"{base['limit_event_count']} events; {mg(base['min_travel_margin_deg'])}"
            n0 = rows.get('IMU noise off')
            contrib['sensor noise (base − IMU noise off) °'] = (b - pr(n0)) if n0 and n0.get('ok') else None
            s2 = rows.get('plant dt/2 (SUBSTEP n=2)')
            contrib['numerical: |base − dt/2| °'] = abs(b - pr(s2)) if s2 and s2.get('ok') else None
            e1 = rows.get('ETD1 electrical (CURRENT_CLAMP)')
            contrib['numerical: |RK4 − ETD1| ° (ETD1 uses the CURRENT_CLAMP drive model)'] = abs(b - pr(e1)) if e1 and e1.get('ok') else None
        out.append(dict(scenario=title, runs=lines, contributions=contrib))
        md.append(f'\n## {title}\n\n' + md_table(lines, [('variant', lambda r: r['item']), ('pointing rms/p95/max °', lambda r: '—' if r['rms'] is None else f"{r['rms']:.4f} / {r['p95']:.4f} / {r['max']:.4f}"),
                                                         ('Δ rms vs base °', lambda r: '—' if r['delta'] is None else f"{r['delta']:+.4f}"),
                                                         ('est roll/pitch rms °', lambda r: r.get('est', '—')), ('command rms °', lambda r: r.get('command', '—')),
                                                         ('actuator rms °', lambda r: r.get('actuator', '—')), ('geometry rms °', lambda r: r.get('geometry', '—')),
                                                         ('sat %', lambda r: '—' if r.get('sat') is None else f"{r['sat']:.2f}"), ('limits', lambda r: r.get('limits', '—')),
                                                         ('min margin °', lambda r: r.get('margin', '—')), ('wall s', lambda r: '—' if r.get('wall') is None else f"{r['wall']:.0f}")]))
        md.append('\nContributions (counterfactual deltas, coupled, not additive):\n\n' + ''.join(
            f"- {k}: {v if isinstance(v, str) else ('—' if v is None else f'{v:+.4f}' if 'Δ' in k or '−' in k else f'{v:.4f}')}\n" for k, v in contrib.items()))
    write(a.out, 'budget', dict(scenarios=out), ''.join(md))
    return out


def study_sensitivity(R, a):
    T60 = T(60., a.quick)
    b = dict(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=T60, drive='CAND')
    plan = [('nominal (fixture IMU, fixture encoder 65536 cts)', desc(**b, est='AIDED'))]
    plan += [(f'{k} [{SYNTH_LABEL}]', desc(**b, est='AIDED', imu=k)) for k in SENSOR_VARIANTS]
    plan += [('encoder HEIDENHAIN ECN 1313, 8192 cts joint (VERIFIED record)', desc(**b, est='AIDED', enc='ECN1313')),
             ('encoder Netzer DS-58, 17 bit = 131072 cts joint (VERIFIED ordered option)', desc(**b, est='AIDED', enc='NETZER17'))]
    plan += [('HISTORICAL_CF nominal', desc(**b, est='HCF')), (f'HISTORICAL_CF gyro_bias_0.1dps [{SYNTH_LABEL}]', desc(**b, est='HCF', imu='gyro_bias_0.1dps')),
             ]
    R.ensure([d for _, d in plan])
    rows = [row_summary(l, d, R.get(d)) for l, d in plan]
    not_varied = {'sample rate': 'NOT VARIED — the control/IMU tick is hard-wired in the protected scenarios/scenario.py '
                                 '(sensor_ticks = ticks_for(0.01, dt); PID sample_time_s 0.01) and the project imu.sample_time component parameter is not '
                                 'bound by application/service.build_scenario; varying it would need a core edit.',
                  'encoder noise': 'NOT VARIED — UNKNOWN for every encoder record (modelled as 0, labelled "noise NOT MODELLED"); a value would be invented.',
                  'gyro bias via project': 'gyro_bias is an IMUParameters field but not part of the project/engineering IMU role (importer KNOWN_ACTIVE: gyro_noise_std, '
                                           'accelerometer_noise_std, tilt_filter_time_s); varied here only by instance substitution, labelled SYNTHETIC.'}
    md = ['# §40 Sensor sensitivity — ' + SYNTH_LABEL + '\n', f'{LABEL_VALIDATION}. Scenario HIGHEST + 20 m/s FROM 225°, {T60:g} s, CAND drive. '
          'IMU levels are multiples/offsets of the fixture values (gyro 2e-4 rad/s, accel 2e-3 m/s² per 100 Hz sample, zero bias), not product data. '
          'Encoder variants use VERIFIED counts.\n\n', md_table(rows, STD_COLS), '\n## Not varied\n\n', ''.join(f'- {k}: {v}\n' for k, v in not_varied.items())]
    write(a.out, 'sensitivity', dict(rows=rows, variants=SENSOR_VARIANTS, label=SYNTH_LABEL, not_varied=not_varied), ''.join(md))
    return rows


USER_REF_SPEEDS = [13.0, 14.0, 14.5, 14.75, 15.0, 16.0, 20.0]   # reference subset for the USER design (full sweep in THRESHOLD.md)
SWEEP = [13.0, 13.5, 14.0, 14.25, 14.5, 14.75, 15.0, 15.25, 15.5, 16.0, 17.0, 18.0, 19.0, 20.0]


def study_candidate(R, a):
    speeds = [14.0, 14.75, 15.0, 20.0] if a.quick else SWEEP
    ub = dict(base='user', sea='USER', frm=225., man='STRAIGHT', drive='CAND')
    plan = [(f'{V:g} m/s 20 s {e}', e, V, 20., desc(**ub, V=V, T=20., est=e)) for e in ('HCF', 'AIDED') for V in speeds]
    T60 = T(60., a.quick); T120 = T(120., a.quick)
    plan += [(f'20 m/s {T60:g} s {e}', e, 20., T60, desc(**ub, V=20., T=T60, est=e)) for e in ('HCF', 'AIDED')]
    if T120:
        plan.append((f'20 m/s {T120:g} s AIDED', 'AIDED', 20., T120, desc(**ub, V=20., T=T120, est='AIDED')))
    # reference: the user's design over the same sweep (historical, as run) for direct comparison
    plan += [(f'USER design {V:g} m/s 20 s HCF', 'USER-HCF', V, 20., desc(base='user', sea='USER', frm=225., man='STRAIGHT', drive='USER', V=V, T=20., est='HCF'))
             for V in (speeds if a.quick else USER_REF_SPEEDS)]
    R.ensure([p[-1] for p in plan])
    rows = []
    for l, e, V, Td, d in plan:
        s = row_summary(l, d, R.get(d)); s.update(est_kind=e, V=V, T=Td); rows.append(s)
    vcrit = {}
    for e in ('HCF', 'AIDED', 'USER-HCF'):
        sel = sorted([r for r in rows if r['est_kind'] == e and r['T'] == 20. and 'in_req' in r], key=lambda r: r['V'])
        if not sel:
            continue
        lost = [r['V'] for r in sel if r.get('lock_lost')]
        fail_req = [r['V'] for r in sel if r.get('in_req', 1) < PASS_FRACTION]
        vcrit[e] = dict(tracking_loss_vcrit=(f"{max([r['V'] for r in sel if r['V'] < min(lost)], default='<tested')}–{min(lost)} m/s" if lost
                                             else f"> {max(r['V'] for r in sel):g} m/s in tested range"),
                        requirement_fail_speeds=fail_req)
    cols = [('case', lambda r: r['label']), ('verdict', lambda r: r['verdict']), ('category', lambda r: r['category']),
            ('pointing rms/p95/max °', lambda r: trio(r.get('pointing'))), ('in req', lambda r: f"{100*r['in_req']:.1f} %" if 'in_req' in r else '—'),
            ('command rms °', lambda r: f3(r.get('command'))), ('sat %', lambda r: f"{r['saturation_pct']:.2f}" if 'in_req' in r else '—'),
            ('I peak AZ/EL A', lambda r: mg(r.get('current_peak_A'))), ('τ peak AZ/EL N m', lambda r: mg(r.get('torque_peak_Nm'))),
            ('avail N m', lambda r: mg(r.get('available_Nm'))), ('τ margin AZ/EL', lambda r: ' / '.join('—' if (r.get('torque_margin') or {}).get(x) is None else f"{r['torque_margin'][x]:.2f}" for x in ('az', 'el'))),
            ('min margin °', lambda r: mg(r.get('min_margin'))), ('lost', lambda r: r.get('lock_lost')), ('wall s', lambda r: f"{r['wall_s']:.0f}" if 'wall_s' in r else '—')]
    md = ['# Addendum §16 — candidate drive over the threshold sweep (user scenario otherwise identical)\n',
          f'{LABEL_VALIDATION}. Scenario = user project (MODERATE Hs1 Tp7 seed 42, FROM 225°, straight, step-on wind at t = 0). CAND = {DRIVE_TEXT["CAND"]}. '
          f'USER design rows (historical, HISTORICAL_CF) are the reference. Criterion {R.req}°.\n\n', md_table(rows, cols),
          '\n## Vcrit\n\n', ''.join(f"- {k}: tracking loss {v['tracking_loss_vcrit']}; requirement ({R.req}°) not met at {v['requirement_fail_speeds']}\n" for k, v in vcrit.items())]
    write(a.out, 'candidate', dict(rows=rows, vcrit=vcrit), ''.join(md))
    return rows


MASTER_2X2 = (('AIDED', 'HIST'), ('GT', 'HIST'), ('AIDED', 'TA_DESIGN'), ('GT', 'TA_DESIGN'))


def study_acceptance(R, a):
    plan = []
    T60 = T(60., a.quick)
    mb = dict(base='new', sea='HIGHEST', V=20., frm=225., man='COURSE', T=T60, drive='CAND')
    cf = {(e, c): desc(**mb, est=e, ctrl=c) for e, c in MASTER_2X2}
    for Td in (T(60., a.quick), T(120., a.quick)):
        if Td is None:
            continue
        b = dict(base='new', sea='HIGHEST', V=20., frm=225., man='COURSE', T=Td)
        plan += [(f'MASTER {Td:g} s: Advanced, AIDED_CF, CAND drive', desc(**b, drive='CAND', est='AIDED')),
                 (f'BASELINE {Td:g} s: historical estimator + PREV drive (historical binding)', desc(**b, drive='PREV', est='HCF'))]
    plan.append((f'WEAK REFERENCE {T60:g} s: USER design (GP 42 C 12.25) + historical estimator', desc(base='new', sea='HIGHEST', V=20., frm=225., man='COURSE', T=T60, drive='USER', est='HCF')))
    R.ensure([d for _, d in plan] + list(cf.values()))
    rows = [row_summary(l, d, R.get(d)) for l, d in plan]
    # 2×2 master counterfactual (review S1-1): the master category defers to it
    attribution = counterfactual_attribution(R.get(cf[('AIDED', 'HIST')]), R.get(cf[('GT', 'HIST')]), R.get(cf[('AIDED', 'TA_DESIGN')]), R.get(cf[('GT', 'TA_DESIGN')]))
    cf_rows = [row_summary(f"{EST_TEXT[e]} × {CTRL_TEXT[c]}", cf[(e, c)], R.get(cf[(e, c)])) for e, c in MASTER_2X2]
    for r in rows:
        if r['run'] == short(cf[('AIDED', 'HIST')]) and attribution['category'] != 'NOT RUN' and r['verdict'] != 'PASS':
            r['single_run_category'] = r['category']; r['category'] = f"{attribution['category']} (2×2 counterfactual)"
        elif r['label'].startswith('MASTER') and r['verdict'] != 'PASS' and attribution['category'] != 'NOT RUN':
            r['category'] += f" (single run; the {T60:g} s 2×2 counterfactual gives {attribution['category']})"
    cols = STD_COLS + [('I rms/peak AZ A', lambda r: f"{r['current_rms_A']['az']:.2f} / {r['current_peak_A']['az']:.2f}" if 'in_req' in r else '—'),
                       ('I rms/peak EL A', lambda r: f"{r['current_rms_A']['el']:.2f} / {r['current_peak_A']['el']:.2f}" if 'in_req' in r else '—'),
                       ('τ rms/peak AZ N m', lambda r: f"{r['torque_rms_Nm']['az']:.1f} / {r['torque_peak_Nm']['az']:.1f}" if 'in_req' in r else '—'),
                       ('τ rms/peak EL N m', lambda r: f"{r['torque_rms_Nm']['el']:.1f} / {r['torque_peak_Nm']['el']:.1f}" if 'in_req' in r else '—'),
                       ('avail N m', lambda r: mg(r.get('available_Nm'))), ('drive eval AZ/EL', lambda r: ' / '.join(str((r.get('drive_result') or {}).get(x)) for x in ('az', 'el')))]
    md = ['# §44 / §45 Master acceptance (HIGHEST + 20 m/s FROM 225° + course change 70→110°) and historical baselines\n',
          f'{LABEL_VALIDATION}. Requirement {R.req}°. The baselines are NOT improved (§45). Frame pacing, audio, plots and ocean-life NORMAL are GUI items '
          'and are NOT covered by this headless study.\n\n', md_table(rows, cols), '\n', _cf_md(cf_rows, attribution, T60, R.req), '\n', VERDICT_RULE, '\n\n', CATEGORY_RULE, '\n']
    for r in rows:
        if 'windows' in r and r['windows']:
            md.append(f"\n{r['label']} — 10 s window pointing RMS °: " + ', '.join(f"{w['t0']:g}–{w['t0']+WINDOW_S:g}: {w['pointing_rms']:.3f}" for w in r['windows']) + '\n')
    write(a.out, 'acceptance', dict(rows=rows, master_2x2=dict(rows=cf_rows, attribution=attribution), verdict_rule=VERDICT_RULE,
                                    category_rule=CATEGORY_RULE), ''.join(md))
    return rows


def _cf_md(cf_rows, att, T60, req):
    """Markdown of the 2×2 master counterfactual (review S1-1)."""
    cell = {r['run'].split(':')[-2] + ':' + r['run'].split(':')[-1]: r for r in cf_rows}
    def c(e, k):
        r = cell.get(f'{e}:{k}')
        if not r or 'in_req' not in r:
            return 'NOT RUN'
        return (f"{r['pointing']['rms']:.3f}° RMS, {100*r['in_req']:.1f} % in {req:g}°, cmd {f3(r.get('command'))} / act {f3(r.get('actuator'))}°, "
                f"{r['verdict']} ({r['category']})")
    out = [f'\n## Master 2×2 counterfactual ({T60:g} s; CAND drive) — estimator × controller\n\n',
           f'Ground truth is {GT_LABEL} (a counterfactual that removes the estimator error, never a design result). Cell categories are '
           'single-run categories; the attribution below is the counterfactual one and overrides them.\n\n',
           '| estimator \\ controller | HISTORICAL_PID (record gains) | TRAVEL_AWARE + design_axis |\n|---|---|---|\n',
           f"| AIDED_CF (eps 0.10 ASSUMED) | {c('AIDED', 'HIST')} | {c('AIDED', 'TA_DESIGN')} |\n",
           f"| GROUND_TRUTH_DIAGNOSTIC | {c('GT', 'HIST')} | {c('GT', 'TA_DESIGN')} |\n\n"]
    if att.get('category') == 'NOT RUN':
        return ''.join(out) + 'Attribution: NOT RUN (a cell is missing).\n'
    out.append(f"**Attribution: {att['category']}** (materiality {100*att['materiality']:.0f} % of base pointing RMS, ASSUMED). "
               f"Removing the estimator error (GT): {att['base_rms_deg']:.3f} → {att['estimator_removed_rms_deg']:.3f}° (−{100*att['delta_estimator']:.0f} %); "
               f"redesigning the controller: → {att['controller_redesigned_rms_deg']:.3f}° (−{100*att['delta_controller']:.0f} %)")
    if att.get('both_rms_deg') is not None:
        out.append(f"; both: → {att['both_rms_deg']:.3f}° (−{100*att['delta_both']:.0f} %; interaction {att['interaction_deg']:+.3f}°, "
                   f"{'super-additive' if att['interaction_deg'] > 0 else 'sub-additive'}). With both removed the verdict is {att['both_verdict']} "
                   f"({100*att['both_in_requirement_fraction']:.1f} % in {req:g}°): the requirement is "
                   + ('met.' if att['requirement_met_with_both_removed'] else 'NOT met even with ideal attitude + designed controller under the ASSUMED 99 % rule.'))
    out.append(f"\n\n{att['estimator_note']}.\n")
    return ''.join(out)


def study_parity(R, a):
    """2 s checks: (1) mirrored runner == run_spec_advanced (no substitution); (2) Advanced HISTORICAL_CF == HISTORICAL run_spec."""
    import numpy as np
    from marine_sat_sim.drive_design import experiment as ex
    out = {}
    d = desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=2., drive='CAND', est='AIDED')
    spec, rec, adv = _spec(d, R.user), _record(d, R.user, R.req), _advanced_spec(d)
    t0 = time.time(); a1, _, _ = ex.run_spec_advanced(spec, rec, adv); a2, _, _, _ = _run_mirrored(spec, rec, adv, None)
    out['mirror_vs_run_spec_advanced_max_abs_diff'] = float(max(abs(float(x[k]) - float(y[k])) for x, y in zip(a1, a2) for k in x if isinstance(x[k], (int, float))))
    d2 = desc(base='new', sea='HIGHEST', V=20., frm=225., man='STRAIGHT', T=2., drive='PREV', est='HCF')
    spec, rec, adv = _spec(d2, R.user), _record(d2, R.user, R.req), _advanced_spec(d2)
    h, _ = ex.run_spec(spec, rec); a3, _, _ = ex.run_spec_advanced(spec, rec, adv)
    common = [k for k in h[0] if k in a3[0] and isinstance(h[0][k], (int, float))]
    out['advanced_HISTORICAL_CF_vs_historical_run_spec_max_abs_diff'] = float(max(abs(float(x[k]) - float(y[k])) for x, y in zip(h, a3) for k in common))
    out['channels_compared'] = len(common); out['wall_s'] = time.time() - t0
    md = '# Parity checks (2 s)\n\n' + ''.join(f'- {k}: {v}\n' for k, v in out.items())
    write(a.out, 'parity', out, md)
    return out


STUDIES = dict(parity=study_parity, counterfactual=study_counterfactual, acceptance=study_acceptance, candidate=study_candidate,
               isolation=study_isolation, budget=study_budget, sensitivity=study_sensitivity, envelope=study_envelope)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('study', choices=list(STUDIES) + ['all'])
    ap.add_argument('--out', default='phase2_out')
    ap.add_argument('--user-project', default=None, help="user's project JSON (needed for envelope/isolation/candidate/budget and the USER drive)")
    ap.add_argument('--requirement-deg', type=float, default=REQUIREMENT_DEG, help='pointing requirement (USER); default 0.25 = user GUI setting')
    ap.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument('--quick', action='store_true', help='screening only: 60 s -> 20 s, 120 s skipped, reduced grids')
    a = ap.parse_args(argv)
    R = Runner(a.out, a.user_project, a.requirement_deg, a.jobs)
    names = list(STUDIES) if a.study == 'all' else [a.study]
    t0 = time.time(); timing = {}
    if a.study == 'all':                         # one pool for every unique run of every study (cache shared)
        allruns = []
        for n in names:
            if n != 'parity':
                allruns += _plan(n, a)
        R.ensure(allruns)
    for n in names:
        t1 = time.time(); STUDIES[n](R, a); timing[n] = time.time() - t1
    (Path(a.out) / 'timing.json').write_text(json.dumps(dict(studies=timing, total_s=time.time() - t0, platform=platform.platform(),
                                                             python=platform.python_version(), jobs=a.jobs, quick=a.quick), indent=1))
    print(f'[done] {time.time()-t0:.0f} s', flush=True)


def _plan(name, a):
    """Descriptors a study needs (used by `all` to run every unique run in one pool before the analyses)."""
    class Rec:
        req = REQUIREMENT_DEG; user = None
        def __init__(self): self.descs = []
        def ensure(self, ds): self.descs += list(ds); raise _Planned(self.descs)
        def get(self, d): return None
    rec = Rec()
    try:
        STUDIES[name](rec, a)
    except _Planned as p:
        return p.descs
    return rec.descs


class _Planned(Exception):
    def __init__(self, descs):
        self.descs = descs


if __name__ == '__main__':
    main()

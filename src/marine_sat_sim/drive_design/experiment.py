"""BASELINE DRIVE versus CANDIDATE DRIVE experiment (headless, reproducible) + export + metadata."""
from __future__ import annotations
import csv, json, math, hashlib, threading, datetime as _dt
from copy import deepcopy
from pathlib import Path
import numpy as np

from .demand import demand, tracking_metrics, wind_torque_bound, SETTLE_S
from .apply import apply_to_scenario, capacity, design_record, catalogue, KEY
from .sizing import evaluate, torque_budget, why_failed, why_works, margin_text

EXPORT_COLUMNS = ['time_s', 'vessel_roll_rad', 'vessel_pitch_rad', 'vessel_yaw_rad', 'target_azimuth_rad', 'antenna_azimuth_rad',
                  'target_elevation_rad', 'antenna_elevation_rad', 'pointing_error_deg', 'az_joint_required_torque_Nm', 'az_torque_available_Nm',
                  'el_joint_required_torque_Nm', 'el_torque_available_Nm', 'az_motor_current_A', 'el_motor_current_A',
                  'az_saturated', 'el_saturated', 'az_limit_hit', 'el_limit_hit', 'wind_speed_mps', 'wind_from_deg']


def scenario_spec(sea='MODERATE', wind_speed=6., wind_from_deg=45., maneuver=None, duration_s=4., satellite_longitude_deg=None):
    return dict(sea=sea, wind_speed=float(wind_speed), wind_from_deg=float(wind_from_deg), maneuver=maneuver, duration_s=float(duration_s),
                satellite_longitude_deg=satellite_longitude_deg)


def spec_from_project(project, duration_s=4.):
    """Capture the project's own scenario inputs: every ocean parameter, wind, target and every experiment override except the shared gear ratio, which belongs to
    the drive of a column (a record sets it, the baseline drops it). A run of this spec therefore has the input set of Run on that project
    (tests/test_redteam3.py compares project_physics_payload). The spec also carries a deep copy of the project itself (`base_project`) so compare()/run_spec()
    start from the USER's project (installed components, IMU installation, engineering) instead of a fresh new_project()."""
    from marine_sat_sim.application.sea_presets import classify
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg
    ocean = next(c.parameters for c in project.graph.components if c.type == 'ocean')
    wind = next(c.parameters for c in project.graph.components if c.type == 'wind')
    sat = next(c.parameters for c in project.graph.components if c.type == 'satellite')
    toward = project.experiment_overrides.get('scenario.wind_heading_rad', wind['direction'])
    overrides = {k: v for k, v in project.experiment_overrides.items() if k != 'gearbox.ratio'}
    return dict(sea=classify(float(ocean['hs_m']), float(ocean['tp_s'])), hs_m=float(ocean['hs_m']), tp_s=float(ocean['tp_s']), seed=ocean.get('seed'), ocean=dict(ocean),
                wind_speed=float(wind['speed']), wind_from_deg=float(wind_from_deg(toward)), maneuver=None, overrides=overrides,
                duration_s=float(duration_s), satellite_longitude_deg=float(sat['longitude_deg']), base_project=deepcopy(project))


def _spec_payload(spec):
    """The spec without the (non-serialisable) base projects, for metadata / export."""
    return {k: v for k, v in spec.items() if k not in ('base_project', 'baseline_project')}


def project_for_spec(spec, record=None, base_project=None):
    """Project for a spec. Starts from a deep copy of `base_project` (or spec['base_project']) — the USER's project
    with its installed components — and applies sea / wind / heading / maneuver / target on top; the baseline
    (record None) also drops any previously applied drive design so it is the plain fixture drive. Without a base
    project a fresh new_project() is used (legacy behaviour)."""
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.application.sea_presets import apply_sea_preset, PRESETS
    from marine_sat_sim.application.maneuvers import PREFIX, to_overrides
    from marine_sat_sim.visualization.wind_instrument import toward_rad, wind_from_deg
    base = base_project if base_project is not None else spec.get('base_project')
    if base is not None:
        from .apply import revert_project
        p = revert_project(deepcopy(base))          # user's project, installed components carried over; drive design dropped
        from .run_context import RUN_WIND_KEY
        if isinstance(p.display, dict) and RUN_WIND_KEY in p.display:     # a recorded run's wind override (run_view_project) is no input of this run
            p.display = {key: value for key, value in p.display.items() if key != RUN_WIND_KEY}
    else:
        p = new_project()
    p.duration_s = spec['duration_s']
    from_project = spec.get('ocean') is not None and spec.get('hs_m') is not None        # a caller that cleared hs_m asked for the sea preset of spec['sea']
    if not from_project and spec.get('sea') in PRESETS:
        apply_sea_preset(p, spec['sea'])
    ocean = next(c for c in p.graph.components if c.type == 'ocean')
    if from_project:
        ocean.parameters = dict(ocean.parameters, **spec['ocean'])
    if spec.get('hs_m') is not None:
        ocean.parameters = dict(ocean.parameters, hs_m=float(spec['hs_m']), tp_s=float(spec['tp_s']))
    if spec.get('seed') is not None:
        ocean.parameters = dict(ocean.parameters, seed=spec['seed'])
    wind = next(c for c in p.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=spec['wind_speed'])
    if spec.get('satellite_longitude_deg') is not None:
        sat = next(c for c in p.graph.components if c.type == 'satellite'); sat.parameters = dict(sat.parameters, longitude_deg=spec['satellite_longitude_deg'])
    overrides = dict(spec.get('overrides') or {})
    if spec.get('maneuver'):
        overrides = {k: v for k, v in overrides.items() if not k.startswith(PREFIX)}
        overrides.update(to_overrides(spec['maneuver']))
    held = overrides.get('scenario.wind_heading_rad', wind.parameters.get('direction'))
    if 'ocean' not in spec or held is None or float(wind_from_deg(held)) != float(spec['wind_from_deg']):      # else the bearing is the project's own, unconverted
        toward = toward_rad(spec['wind_from_deg'])
        if toward > math.pi:
            toward -= 2*math.pi
        overrides['scenario.wind_heading_rad'] = float(toward)
    p.experiment_overrides = overrides
    if record:
        from .apply import apply_to_project
        apply_to_project(p, record)
    return p.validate_project(True)


class ComparisonCancelled(Exception):
    """The operator cancelled the BASELINE vs CANDIDATE comparison: it has no result, partial rows are never returned."""


COMPARISON_CANCEL = threading.Event()          # set by cancel_comparison(), read once per solver tick of a comparison run
_COMPARISON_LOCK = threading.Lock()
_comparisons_running = 0


def comparison_running():
    return _comparisons_running > 0


def cancel_comparison():
    """Ask the running comparison to stop at its next solver tick. False when none is running (nothing is set, so no later comparison starts cancelled)."""
    with _COMPARISON_LOCK:
        if _comparisons_running <= 0:
            return False
        COMPARISON_CANCEL.set()
        return True


class _Cancellable:
    """The scenario with a cancel check before each controller sample; everything else is the scenario's own."""
    def __init__(self, scenario, token):
        self._scenario, self._token = scenario, token

    def sample_and_control(self, tick, t, state):
        if self._token.is_set():
            raise ComparisonCancelled('BASELINE vs CANDIDATE comparison cancelled by the operator: no result')
        return self._scenario.sample_and_control(tick, t, state)

    def __getattr__(self, name):
        return getattr(self._scenario, name)


def run_spec(spec, record=None, base_project=None, cancel=None):
    """Run one configuration; returns rows. The candidate enters only through the protected physics edit. `cancel`: a threading.Event that stops the run
    with ComparisonCancelled when set."""
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    p = project_for_spec(spec, record, base_project); scenario = build_scenario(p)
    if record:
        apply_to_scenario(scenario, record)
    return SimulationEngine(p.dt_s, p.duration_s).run(scenario if cancel is None else _Cancellable(scenario, cancel)), p


def run_spec_advanced(spec, record, advanced_spec, base_project=None):
    """ADVANCED ENGINEERING MODE twin of run_spec (thin re-export of advanced/runner.run_spec_advanced; explicitly selected,
    labelled). Returns (rows, project, metadata). run_spec above stays the HISTORICAL path, unchanged."""
    from marine_sat_sim.advanced.runner import run_spec_advanced as _run
    return _run(spec, record, advanced_spec, base_project)


# Gear-ratio comparison tolerance (D1, round-2 red team). The ratio is read as the median of motor position / joint angle,
# NOT rounded (12.25 stays 12.25). Two ratios are "the same drive" when |a - b| <= RATIO_FLOAT_ULPS * eps64 * |a|.
# RATIO_FLOAT_ULPS = 64  ASSUMED headroom on the float64 rounding of the recorded product N*θ and of the quotient (≈1 ulp
# each). Rows are written with repr() precision (csv.DictWriter str(float)), so a CSV replay reads back the same floats.
# The per-sample spread (max |q_i - median|) is REPORTED (ratio_from_rows_detail) but deliberately NOT added to the
# tolerance: rows with different per-axis ratios (ADVANCED) have a large spread that must not swallow a real mismatch.
RATIO_FLOAT_ULPS = 64        # ASSUMED (ulps of headroom, float64)


def ratio_from_rows_detail(rows, min_angle_rad=.05):
    """dict(ratio=median quotient, spread=max |q_i - median|, tolerance, n) or None when not derivable."""
    vals = []
    for r in rows:
        for mk, jk in (('az_motor_position_rad', 'antenna_azimuth_rad'), ('el_motor_position_rad', 'antenna_elevation_rad')):
            m, j = r.get(mk), r.get(jk)
            if m is None or j is None or abs(float(j)) <= min_angle_rad:
                continue
            vals.append(float(m)/float(j))
    if not vals:
        return None
    v = np.asarray(vals, dtype=float); ratio = float(np.median(v))
    if not ratio > 0:
        return None
    spread = float(np.max(np.abs(v - ratio)))
    return dict(ratio=ratio, spread=spread, n=int(v.size), tolerance=ratio_tolerance(ratio))


def ratio_tolerance(ratio):
    """Labelled comparison tolerance for a gear ratio read from rows (see RATIO_FLOAT_ULPS)."""
    return RATIO_FLOAT_ULPS * float(np.finfo(float).eps) * abs(float(ratio))


def ratio_matches(rows_ratio, reference_ratio, tolerance=None):
    """True when the ratio read from rows equals `reference_ratio` within the labelled tolerance (no integer rounding)."""
    tol = ratio_tolerance(rows_ratio) if tolerance is None else float(tolerance)
    return abs(float(rows_ratio) - float(reference_ratio)) <= tol


def ratio_from_rows(rows, min_angle_rad=.05):
    """Shared gear ratio of the run that produced `rows`: the MEDIAN of motor position / joint angle over the samples with
    |joint angle| > min_angle_rad (both channels are recorded by the scenario), NOT rounded (a 12.25 gearbox reads 12.25).
    None when not derivable. Compare with ratio_matches / ratio_from_rows_detail()['tolerance']."""
    d = ratio_from_rows_detail(rows, min_angle_rad)
    return None if d is None else d['ratio']


def evaluate_run(rows, project, record=None, design_margin=1.0, settle_s=SETTLE_S, pointing_requirement_deg=None, ran=None):
    """Demand, torque budget, evaluation of the installed drive and tracking metrics for one run.
    The gear ratio is derived from the rows themselves (D-06) and falls back to the project's installed ratio;
    `ratio_source` and `ratio_warning` say which was used and whether the project changed since the run.
    ran = run_context.drive_of_run of the run's manifest: that drive is evaluated and nothing about a drive is read from `project`."""
    from .apply import capacity_of, drive_name
    record = record if ran is None else ran['record']
    cap = capacity(project) if ran is None else capacity_of(ran['az'], ran['el'], ran['gearbox'], ran['label'])
    project_ratio = cap['ratio']
    rr = ratio_from_rows_detail(rows)
    rows_ratio = None if rr is None else rr['ratio']
    if rows_ratio is not None:
        ratio = rows_ratio; ratio_source = f'rows (motor position / joint angle, {rows_ratio:g})'
    else:
        ratio = project_ratio; ratio_source = f"{'run record' if ran else 'project installed drive'} ({project_ratio:g}); not derivable from rows"
    ratio_warning = None
    if rows_ratio is not None and not ratio_matches(rows_ratio, project_ratio, rr['tolerance']):
        ratio_warning = (f'rows were produced with gear ratio {rows_ratio:g} but the project now has ratio {project_ratio:g}: '
                         'the analysed run predates the current drive (APPLY/REVERT after Run) — run again for a consistent evaluation'
                         if ran is None else f'rows were produced with gear ratio {rows_ratio:g} but their run record names ratio {project_ratio:g}: rows and record do not belong to one run')
    d = demand(rows, ratio, settle_s); motors, gearboxes = catalogue()
    if ran is not None:
        am, em, g = ran['az'], ran['el'], ran['gearbox']
    elif record:
        am, em, g = motors[record['az_motor']], motors[record['el_motor']], gearboxes[record['gearbox']]
    else:
        from .apply import unrecorded_specs
        am, em, g = unrecorded_specs(project)
    ev = {'az': evaluate(am, g, d['az'], design_margin, 'az'), 'el': evaluate(em, g, d['el'], design_margin, 'el')}
    wind_speed = float(rows[-1].get('wind_speed_mps', 0.)) if rows else 0.
    out = dict(demand=d, evaluation=ev, budget={a: torque_budget(d[a], ev[a], a) for a in ('az', 'el')}, tracking=d['tracking'],
               wind_bound=wind_torque_bound(wind_speed), capacity=cap, ratio=ratio, ratio_source=ratio_source, ratio_warning=ratio_warning,
               evaluated_drive=dict(az_motor=am.id, el_motor=em.id, gearbox=g.id, label=cap['label'] if ran else (record or {}).get('label') or drive_name(project)),
               why=(why_works(ev, d['tracking']) if all(e['result'] in ('PASS', 'MARGINAL') for e in ev.values()) and d['tracking']['saturation_fraction'] < .05
                    else why_failed(d, ev, d['tracking'])))
    # criterion = the one the HUD / lock state uses (project.display), unless the caller passes the run-time value (0 = NOT DEFINED)
    req = _display_requirement(project) if pointing_requirement_deg is None else (float(pointing_requirement_deg) or None)
    out['verdict'] = tracking_verdict(rows, out, req, settle_s, motors=(am, em))
    out['drive_status'] = ran['status'] if ran else _record_status(record) if record else None
    return out


# ------------------------------------------------------------------------------------------- tracking verdict (§15 / §19)
LIMIT_ORDER = ('current', 'voltage', 'travel', 'estimator', 'visibility')    # evidence priority for ties (DRIVE DESIGN messaging)
LOSS_REASON = dict(current='POINTING LOSS — ACTUATOR SATURATION', voltage='POINTING LOSS — ACTUATOR SATURATION', travel='POINTING LOSS — TRAVEL LIMIT',
                   estimator='POINTING LOSS — ESTIMATOR ERROR', visibility='POINTING LOSS — TARGET OUTSIDE REACHABLE ENVELOPE')


def _display_requirement(project):
    """The pointing requirement the HUD / lock state uses: project.display['pointing_requirement_deg'] (None = NOT DEFINED)."""
    v = (getattr(project, 'display', None) or {}).get('pointing_requirement_deg')
    return float(v) if v else None


def _first(t, flags):
    idx = np.flatnonzero(flags)
    return (float(t[idx[0]]), bool(flags[idx[0]:].all())) if len(idx) else (None, False)


def tracking_verdict(rows, ev, requirement_deg=None, settle_s=SETTLE_S, motors=None):
    """Headline 'TRACKING REQUIREMENT MET / NOT MET' with the limiting axis, the primary limit and the first causal events,
    derived ONLY from the recorded rows and the existing evaluation (sizing.evaluate results):
      * met      = pointing_error_deg <= requirement on every sample of the tracking window t >= settle_s (the same ASSUMED
                   start-up window as the sizing); the fraction in tolerance is reported as well;
      * classes  = recorded flags per sample: current limit ({ax}_current_limit_active), bus-voltage saturation
                   ({ax}_voltage_saturated), travel limit ({ax}_limit_hit), estimator (attitude_command_error_deg > requirement,
                   only when the run carries the ADVANCED estimator-vs-truth columns), visibility (satellite_visible False);
      * primary  = the class active on the most out-of-tolerance tracking samples (ties: LIMIT_ORDER); when no class is
                   active on most of them the loss is reported UNATTRIBUTED (never guessed);
      * limiting axis = the axis whose first event of the primary class comes first;
      * WHY      = the first limit event and the time-ordered first events (current / voltage / travel / disturbance >
                   available / estimator / requirement exceeded), each with 'latched' when the flag stays on to the end.
    Without a requirement the headline is 'TRACKING REQUIREMENT NOT DEFINED' and the limit is judged over the tracking window."""
    from .demand import _col, _flags
    n = len(rows)
    t = _col(rows, 'time_s'); err = _col(rows, 'pointing_error_deg')
    window = t >= settle_s if n else np.zeros(0, bool)
    if n and not window.any():
        window = np.ones(n, bool)
    keys = set(rows[0]) if n else set()
    cls = {}
    for c, key in (('current', '{}_current_limit_active'), ('voltage', '{}_voltage_saturated'), ('travel', '{}_limit_hit')):
        cls[c] = {a: _flags(rows, key.format(a)) for a in ('az', 'el')}
    est_available = 'attitude_command_error_deg' in keys
    gt = est_available and bool(_col(rows, 'estimator_is_ground_truth_diagnostic').max() > 0) if n else False
    est_err = None
    if est_available:
        valid = _flags(rows, 'estimator_columns_valid') if 'estimator_columns_valid' in keys else np.ones(n, bool)
        est_err = np.where(valid, _col(rows, 'attitude_command_error_deg'), 0.)
        if requirement_deg:
            cls['estimator'] = {'cmd': est_err > requirement_deg}
    if 'satellite_visible' in keys:
        cls['visibility'] = {'los': ~_flags(rows, 'satellite_visible')}
    any_flag = {c: np.any(np.vstack(list(v.values())), axis=0) for c, v in cls.items()}
    out = np.zeros(n, bool) if not requirement_deg else (err > requirement_deg) & window
    met = None if not requirement_deg else not bool(out.any())
    scope = out if requirement_deg else window
    counts = {c: int((f & scope).sum()) for c, f in any_flag.items()}
    total = int(scope.sum())
    unexplained = int((scope & ~np.any(np.vstack(list(any_flag.values())), axis=0)).sum()) if any_flag and total else total
    ranked = sorted((c for c in counts if counts[c] > 0), key=lambda c: (-counts[c], LIMIT_ORDER.index(c)))
    primary = ranked[0] if ranked and counts[ranked[0]] >= unexplained else None
    if met:
        primary = None
    # events (whole run)
    events = []
    names = dict(current='current limit', voltage='bus-voltage saturation', travel='travel limit')
    for c in ('current', 'voltage', 'travel'):
        for a in ('az', 'el'):
            t0, latched = _first(t, cls[c][a])
            if t0 is not None:
                events.append(dict(t=t0, kind=c, axis=a, text=f'{a.upper()} {names[c]}' + (' (latched to the end of the run)' if latched else '')))
    evaluation = ev.get('evaluation', {})
    for a in ('az', 'el'):
        e = evaluation.get(a) or {}
        avail = e.get('available_continuous_Nm')
        if avail and keys >= {f'{a}_wind_torque_Nm'}:
            dist = np.abs(_col(rows, f'{a}_wind_torque_Nm') + _col(rows, f'{a}_gravity_torque_Nm') + _col(rows, f'{a}_base_disturbance_torque_Nm'))
            t0, latched = _first(t, dist > avail)
            if t0 is not None:
                events.append(dict(t=t0, kind='disturbance', axis=a, text=f'{a.upper()} disturbance |wind + gravity + base| > available {avail:.2f} N m'
                                   + (' (latched)' if latched else '')))
    if est_err is not None and requirement_deg:
        t0, _ = _first(t, est_err > requirement_deg)
        if t0 is not None:
            events.append(dict(t=t0, kind='estimator', axis=None, text=f'attitude-estimator command error > {requirement_deg:g}°'))
    if 'visibility' in cls:
        t0, _ = _first(t, cls['visibility']['los'])
        if t0 is not None:
            events.append(dict(t=t0, kind='visibility', axis=None, text='target not visible'))
    if requirement_deg:
        t0, _ = _first(t, err > requirement_deg)
        if t0 is not None:
            events.append(dict(t=t0, kind='requirement', axis=None, text=f'pointing error > requirement {requirement_deg:g}° (first, incl. start-up)'))
        t1, latched = _first(t, out)
        if t1 is not None and t1 != t0:
            events.append(dict(t=t1, kind='requirement', axis=None, text=f'pointing error > requirement {requirement_deg:g}° in the tracking window t ≥ {settle_s:g} s'
                               + (' (never recovered)' if latched else '')))
    events.sort(key=lambda x: (x['t'], x['kind'] == 'requirement'))
    first_limit = next((x for x in events if x['kind'] in ('current', 'voltage', 'travel', 'disturbance', 'estimator', 'visibility')), None)
    # limiting axis and numbers
    axis = None
    if primary in ('current', 'voltage', 'travel'):
        firsts = [(x['t'], x['axis']) for x in events if x['kind'] == primary]
        axis = min(firsts)[1] if firsts else None
    margins = {a: (evaluation.get(a) or {}).get('torque_margin') for a in ('az', 'el')}
    num_axis = axis or (min((a for a in margins if margins[a] is not None), key=lambda a: margins[a], default=None) if primary in (None, 'current', 'voltage', 'travel') else None)
    e = evaluation.get(num_axis) or {}
    fmt = lambda v, d=2: 'UNKNOWN' if v is None else f'{v:.{d}f}'
    limit_text = _limit_text(primary, e, motors, num_axis, est_err, requirement_deg, rows, gt, est_available)
    numbers = (f"REQUIRED: {fmt(e.get('required_peak_Nm'))} N m (tracking peak) · AVAILABLE: {fmt(e.get('available_continuous_Nm'))} N m · "
               f"MARGIN: {margin_text(e, 'torque_margin')}") if e else ''
    if requirement_deg:
        head = 'TRACKING REQUIREMENT MET' if met else 'TRACKING REQUIREMENT NOT MET'
    else:
        head = 'TRACKING REQUIREMENT NOT DEFINED'
    within = float(np.mean(~out[window])) if (requirement_deg and window.any()) else None
    parts = [head]
    if requirement_deg:
        parts.append(f"pointing error ≤ {requirement_deg:g}° on {100*within:.1f} % of t ≥ {settle_s:g} s (peak {float(err[window].max()) if window.any() else 0.:.3f}°)")
    if not met:
        if axis:
            parts.append(f'LIMITING AXIS: {axis.upper()}')
        parts.append(f'PRIMARY LIMIT: {limit_text}')
        if numbers and axis:
            parts.append(numbers)
        elif numbers and num_axis:
            parts.append(f'WORST DRIVE MARGIN: {num_axis.upper()} {numbers}')
    elif numbers and num_axis:
        parts.append(f'WORST DRIVE MARGIN: {num_axis.upper()} {numbers}')
    other = [a for a in ('az', 'el') if a != axis and margins.get(a) is not None]
    if axis and other and not met:
        o = evaluation[other[0]]
        parts.append(f"{other[0].upper()}: REQUIRED {fmt(o.get('required_peak_Nm'))} N m · AVAILABLE {fmt(o.get('available_continuous_Nm'))} N m · MARGIN {margin_text(o, 'torque_margin')}")
    reason = None
    if requirement_deg and not met:
        reason = LOSS_REASON.get(primary, 'POINTING LOSS — NOT ATTRIBUTED (no recorded limit explains most out-of-tolerance samples)')
        if primary in ('current', 'voltage') and any(x['kind'] == 'travel' for x in events):
            reason += ' → TRAVEL LIMIT'
    why = []
    if first_limit is not None:
        why.append(f"FIRST LIMIT EVENT t = {first_limit['t']:.3f} s: {first_limit['text']}")
    why += [f"t = {x['t']:.3f} s  {x['text']}" + ('  ◀ first limit event' if x is first_limit else '') for x in events]
    if not events:
        why.append('no current-limit, voltage-saturation, travel-limit, disturbance > capacity or requirement event recorded')
    return dict(headline=' · '.join(parts), state=head, met=met, requirement_deg=requirement_deg, settle_s=float(settle_s), fraction_within=within,
                limiting_axis=axis if not met else None, primary=primary, primary_text=limit_text, counts=counts, unexplained=unexplained,
                samples_in_scope=total, engineering_reason=reason, events=events, first_limit_event=first_limit, why=why,
                estimator_columns=est_available, criterion_source='USER-DEFINED POINTING ERROR REQUIREMENT (project.display)' if requirement_deg else 'NOT DEFINED',
                met_rule=met_rule_text(settle_s))


def met_rule_text(settle_s=SETTLE_S):
    """Label of the DRIVE DESIGN 'met' rule (review S2-8): the tools use different, labelled criteria that are not interchangeable."""
    return (f'MET RULE (DRIVE DESIGN): pointing error ≤ requirement on EVERY sample (100 %) with t ≥ {settle_s:g} s (ASSUMED start-up settle window, '
            'drive_design.demand.SETTLE_S). Not interchangeable with the Phase-2 studies (examples/phase2_studies.py: PASS ≥ 99 %, MARGINAL ≥ 90 % '
            'of t ≥ SETTLE_S, ASSUMED) or the THRESHOLD tables (≥ 99 % after 2 s)')


def _limit_text(primary, e, motors, axis, est_err, requirement_deg, rows, gt, est_available):
    if primary == 'current' and e:
        m = None if not motors or axis is None else motors[0 if axis == 'az' else 1]
        if m is not None and m.K and m.I_cont:
            eta = e.get('efficiency'); N = e.get('ratio')
            v = m.K*m.I_cont*N*(eta if eta is not None else 1.)
            return (f"current-limited joint torque K·I_lim·N{'·η' if eta is not None else ''} = {m.K:g} N m/A × {m.I_cont:g} A × {N:g}"
                    + (f' × {eta:g}' if eta is not None else '') + f" = {v:.2f} N m" + ('' if eta is not None else ' (lossless-gear upper bound)'))
        return 'motor current limit (recorded current-limit flag)'
    if primary == 'voltage':
        m = None if not motors or axis is None else motors[0 if axis == 'az' else 1]
        stall = e.get('stall_bound_Nm') if e else None
        assumed = ' ASSUMED' if e and 'V_bus' in (e.get('assumed_inputs') or {}) else ''     # G-033: an assumed bus reads so wherever its numbers show
        return (f"bus-voltage saturation (V_bus {m.V_bus:g} V{assumed}" if m is not None and m.V_bus else 'bus-voltage saturation (') + \
               (f"; stall bound K·V_bus/R·N = {stall:.2f} N m{' (' + e['margin_status']['stall_bound_Nm'] + ')' if assumed and (e.get('margin_status') or {}).get('stall_bound_Nm', '').startswith('ASSUMED') else ''})" if stall else ')')
    if primary == 'travel':
        from .demand import _col
        mins = [float(_col(rows, f'{a}_travel_margin_rad').min()) for a in ('az', 'el') if rows and f'{a}_travel_margin_rad' in rows[0]]
        return 'mechanical travel limit reached (recorded limit-hit flag)' + (f'; minimum travel margin {math.degrees(min(mins)):.2f}°' if mins else '')
    if primary == 'estimator':
        return f'attitude-estimator command error (peak {float(np.max(est_err)):.3f}° > requirement {requirement_deg:g}°; ADVANCED estimator-vs-truth columns)'
    if primary == 'visibility':
        return 'target not visible (outside the reachable / visible envelope, recorded satellite_visible = False)'
    if requirement_deg:
        note = ('' if est_available else '; HISTORICAL rows carry no estimator-vs-truth columns — run ADVANCED ENGINEERING MODE '
                '(estimator diagnostics) to attribute') + ('' if not gt else '; ground-truth attitude diagnostic run: estimator excluded')
        return 'UNATTRIBUTED — no current-limit, voltage, travel, estimator or visibility flag on most out-of-tolerance samples' + note
    return 'no recorded limit in the tracking window (drive evaluation only)'


BASELINE_COLUMN, CANDIDATE_COLUMN = 'BASELINE', 'CANDIDATE'
TABLE_WINDOW = 'table = demand.tracking_metrics over the whole run, start-up included; run_verdict and column RMS = the tracking window of the result'


def _column(name, rows, project, evaluation, spec):
    """What one column of a comparison is: the run that made it (mode, drive, ratio, estimator, scenario, End, window), its manifest and its result. MET and
    NOT MET pass through the rules of application/run_verdict, like any run: the verdict of `evaluation` is replaced, it does not stand beside the result."""
    from uuid import uuid4
    from marine_sat_sim.application import run_manifest, run_verdict
    from . import run_context as rc
    ran = project.model_copy(update=dict(display={key: value for key, value in project.display.items() if key != run_manifest.ADVANCED_KEY}))     # run_spec is the HISTORICAL path
    manifest = run_manifest.build(ran)
    result = run_verdict.evaluate(rows, manifest, dict(run_state='COMPLETED'))
    evaluation['run_result'] = result
    evaluation['verdict'] = run_verdict.merged_verdict(evaluation['verdict'], result)
    run_id = f'COMPARE-{uuid4().hex[:12]}'
    record = run_manifest.seal_result(dict(run_manifest.finalize(manifest, dict(run_id=run_id, run_state='COMPLETED')), result=result))
    shown = run_verdict.display_result(result, rows, record)     # what every surface shows (servo-loss class, NEXT); the sealed result is unchanged
    drive = manifest.drive
    return dict(name=name, model_mode=manifest.model_mode, drive=evaluation['evaluated_drive']['label'], motors=dict(az=drive['az_motor'], el=drive['el_motor']),
                gearbox=drive['gearbox'], ratio=evaluation['ratio'], estimator=rc.estimator_info({}, rows)['label'], scenario=_spec_payload(spec),
                duration_s=manifest.environment['duration_s'], requirement=run_manifest.requirement_label(manifest), window_s=result['window_s'],
                manifest_id=manifest.manifest_id, run_id=run_id, run_verdict=run_verdict.result_line(shown), record=record)


def compare(spec, record, design_margin=1.0, base_project=None):
    """BASELINE vs CANDIDATE, cancellable (cancel_comparison): a cancelled comparison raises ComparisonCancelled and returns nothing."""
    global _comparisons_running
    with _COMPARISON_LOCK:
        _comparisons_running += 1
        COMPARISON_CANCEL.clear()
    try:
        result = _compare(spec, record, design_margin, base_project)
        if COMPARISON_CANCEL.is_set():                  # a cancel accepted after the last solver tick: the comparison still ends without a result
            raise ComparisonCancelled('comparison cancelled after its last solver tick')
        return result
    finally:
        with _COMPARISON_LOCK:
            _comparisons_running -= 1
            if _comparisons_running <= 0:
                COMPARISON_CANCEL.clear()


def _compare(spec, record, design_margin=1.0, base_project=None):
    """Same sea / wind / heading / maneuver / target / duration / initial state: baseline then candidate. Both runs
    start from a deep copy of the USER's project (spec['base_project'] from spec_from_project, or `base_project`),
    so installed components carry over; the baseline is that project with the drive design reverted. spec['baseline_project']
    (the DRIVE DESIGN panel: apply.true_baseline) replaces it for the first run. A first column whose drive is not the baseline fixture
    is not called BASELINE: it is named after what ran."""
    from_user = base_project is not None or spec.get('base_project') is not None
    baseline_from = spec.get('baseline_project') if base_project is None else base_project
    base_rows, base_project_run = run_spec(spec, None, baseline_from, COMPARISON_CANCEL); cand_rows, cand_project = run_spec(spec, record, base_project, COMPARISON_CANCEL)
    base_project = base_project_run
    base = evaluate_run(base_rows, base_project, None, design_margin); cand = evaluate_run(cand_rows, cand_project, record, design_margin)
    from .apply import modified_drive
    changed = modified_drive(base_project)
    columns = dict(baseline=_column(f"INSTALLED {changed['label']}" if changed else BASELINE_COLUMN, base_rows, base_project, base, spec),
                   candidate=_column(CANDIDATE_COLUMN, cand_rows, cand_project, cand, spec))
    keys = ('pointing_error_rms_deg', 'pointing_error_peak_deg', 'az_tracking_error_rms_deg', 'el_tracking_error_rms_deg', 'current_peak_A',
            'current_rms_A', 'motor_torque_peak_Nm', 'motor_speed_peak_rad_s', 'saturation_fraction', 'saturation_duration_s', 'saturation_events',
            'travel_limit_events', 'travel_limit_fraction')
    table = [(k, base['tracking'][k], cand['tracking'][k]) for k in keys]
    return dict(spec=_spec_payload(spec), baseline=base, candidate=cand, table=table, table_window=TABLE_WINDOW, baseline_rows=base_rows, candidate_rows=cand_rows, columns=columns,
                run_projects=dict(baseline=base_project, candidate=cand_project),
                project_base=('USER PROJECT (deep copy; installed components carried over' + ('; the first column runs the baseline gear)' if spec.get('baseline_project') is not None else ')'))
                if from_user else 'new_project() (legacy: no base project in the spec)',
                metadata=dict(baseline=metadata(spec, base_project, None, design_margin), candidate=metadata(spec, cand_project, record, design_margin)))


def _versions():
    import marine_sat_sim
    v = getattr(marine_sat_sim, '__version__', 'unknown')          # single source of truth (A1-05)
    return dict(simulation_version=v, software_version=v, drive_design_version='1.1 (2026-10-31)', wind_model='SYNTHETIC ANTENNA WIND-LOAD MODEL · SOFTWARE-VERIFIED · PHYSICAL VALIDATION PENDING',
                scenario_model='hydrodynamic_seakeeping_demo 0.3.0 (recorded Cummins sea, coupled AZ/EL plant)')


def metadata(spec, project, record, design_margin=1.0, pointing_requirement_deg=None, run_metadata=None, ran=None):
    """Experiment metadata record for later research (reproducibility).
    pointing_requirement_deg = the criterion the HUD / lock state used: the caller's run-time value when given (DRIVE DESIGN
    panel: project.display at run start), else project.display['pointing_requirement_deg'] (0 / None = NOT DEFINED). The value
    stored in the design record (written at APPLY DESIGN time, possibly stale) is kept separately and labelled.
    run_metadata = metadata of the run whose rows are exported (DRIVE DESIGN panel). None keeps the legacy record unchanged.
    Given: the record also carries model_mode, the estimator kind and the ground-truth 'DIAGNOSTIC ONLY — NOT A SENSOR' flag
    (drive_design.run_context.export_fields); for an ADVANCED run the motors / gearboxes / rotor binding / controller are those
    of the run (run_context.advanced_drivetrain) and the design-record drive is kept separately and labelled. Raises
    run_context.AdvancedRunRefused when the ADVANCED drivetrain cannot be established (never the wrong drive).
    ran = run_context.drive_of_run of the run's manifest: every drive field and drive_design_status say what ran; `project` then supplies conditions only (a
    run_view_project). run_context.UNRECORDED: an ADVANCED run with no record, its entries come from the run metadata alone."""
    from .apply import installed_specs
    record = record if ran is None else ran['record']
    am, em, g = installed_specs(project) if ran is None or ran['az'] is None else (ran['az'], ran['el'], ran['gearbox'])
    _req = _display_requirement(project) if pointing_requirement_deg is None else (float(pointing_requirement_deg) or None)
    ocean = next(c.parameters for c in project.graph.components if c.type == 'ocean')
    sat = next(c.parameters for c in project.graph.components if c.type == 'satellite')
    wind, wind_labels = _wind_payload(spec, project, run_metadata)
    payload = dict(scenario=_spec_payload(spec), sea=dict(preset=spec['sea'], hs_m=ocean['hs_m'], tp_s=ocean['tp_s'], gamma=ocean.get('gamma'), seed=ocean['seed']),
                   wind=wind,
                   heading=project.experiment_overrides.get('scenario.heading_rad'), maneuver=spec.get('maneuver'),
                   target=dict(type='GEO', longitude_deg=sat['longitude_deg']),
                   az_motor=dict(id=am.id, name=f'{am.manufacturer} {am.model}', source=am.source, adapter=am.adapter, status=am.status),
                   el_motor=dict(id=em.id, name=f'{em.manufacturer} {em.model}', source=em.source, adapter=em.adapter, status=em.status),
                   az_gearbox=dict(id=g.id, name=f'{g.manufacturer} {g.model}', ratio=g.ratio, source=g.source, status=g.status, note='single gearbox instance in the protected binding (shared AZ/EL ratio)'),
                   el_gearbox=dict(id=g.id, name=f'{g.manufacturer} {g.model}', ratio=g.ratio, source=g.source, status=g.status),
                   controller=(record or {}).get('controller') or (ran or {}).get('controller') or dict(kp=60., ki=12., kd=12., lower=-24., upper=24., status='baseline fixture PID'),
                   pointing_requirement_deg=_req, pointing_requirement_source=('USER-DEFINED POINTING ERROR REQUIREMENT (project.display at run time; HUD / lock criterion)'
                                                                               if _req else 'NOT DEFINED (no user pointing requirement at run time)'),
                   design_record_pointing_requirement_deg=dict(value=(record or {}).get('pointing_requirement_deg'),
                                                               status='value stored in the drive-design record at APPLY DESIGN time; NOT the run criterion'),
                   design_margin=design_margin,
                   model_versions=_versions(), component_provenance={'az_motor': am.source, 'el_motor': em.source, 'gearbox': g.source},
                   random_seed=dict(ocean=ocean['seed'], sensors='scenario fixture seeds 101–105'), drive_design=record,
                   drive_design_status=ran['status'] if ran else _record_status(record),
                   software_version=_versions()['software_version'],
                   rotor_inertia_binding='J_rotor NOT dynamically bound (fixture rotor 0.002 kg m² in every run; datasheet value reported only)',
                   legacy_fingerprint_note=('the legacy evidence_manifest scientific_fingerprint is PROJECT-ONLY: it hashes the project and ignores role '
                                            'overrides (drive-design motors / controller), so two runs with different applied drives can share a fingerprint'),
                   settle_window_s=dict(value=SETTLE_S, status='ASSUMED start-up settle window excluded from the tracking peak'),
                   created=_dt.datetime.now(_dt.timezone.utc).isoformat(timespec='seconds'), result_class='SIMULATION-BASED ENGINEERING DESIGN RESULT under the stated model assumptions')
    if wind_labels:                                   # prose of a wind override: outside scenario_id
        payload['wind_labels'] = wind_labels
    if run_metadata is not None:
        _run_context_metadata(payload, run_metadata, record, project, ran)
    payload['scenario_id'] = hashlib.sha256(json.dumps({k: payload[k] for k in ('scenario', 'sea', 'wind', 'heading', 'maneuver', 'target', 'az_motor', 'el_motor', 'az_gearbox', 'controller')},
                                                       sort_keys=True, default=str).encode()).hexdigest()[:16]
    return payload


STEADY_WIND_MODEL = 'SteadyWind + radome DragLoad (Cd 0.6, A 1 m2) · synthetic fixture'
GUST_WIND_MODEL = 'GustWind {model} over SteadyWind + radome DragLoad (Cd 0.6, A 1 m2) · synthetic fixture'
OVERRIDE_LABEL = 'ADVANCED WIND OVERRIDE'
METADATA_WIND_SOURCE = "run metadata (configuration.wind = the run's wind object; advanced.wind labels)"


def _metadata_wind_override(run_metadata):
    """The wind override of a run read from its metadata (configuration.wind is the wind object that ran): None for a steady-wind run."""
    config = (run_metadata or {}).get('configuration') if isinstance(run_metadata, dict) else None
    wind = config.get('wind') if isinstance(config, dict) else None
    if not isinstance(wind, dict) or 'gust_gain' not in wind:
        return None
    labels = ((run_metadata.get('advanced') or {}).get('wind') or {}) if isinstance(run_metadata.get('advanced'), dict) else {}
    gain = wind.get('gust_gain')
    return dict(effective_speed_m_s=wind.get('speed_mps'), project_speed_m_s=wind.get('base_speed_mps'),
                project_wind_ignored=wind.get('speed_mps') != wind.get('base_speed_mps'), validity_class=wind.get('validity_class'),
                gust=dict(model=wind.get('gust_model'), enabled=bool(gain), gain=gain, seed=wind.get('gust_seed'), z_m=wind.get('z_m'),
                          n_components=wind.get('n_components'), f_min_hz=wind.get('f_min_hz'), f_max_hz=wind.get('f_max_hz')),
                validity_label=labels.get('validity_label') or wind.get('validity_label'), labels=labels or None, source=METADATA_WIND_SOURCE)


def _wind_payload(spec, project, run_metadata=None):
    """(wind, labels) of the exported run. A steady-wind run keeps the legacy block (project speed, SteadyWind) unchanged, labels None. An ADVANCED wind
    override is read from the run's manifest (run_context.run_view_project put it on the view project as RUN_WIND_KEY), else from the run metadata's wind
    object, never from the open project: speed = the speed that ran, gust gain / seed / z / band / N, class key; its prose goes to `labels`, outside
    scenario_id."""
    from .run_context import RUN_WIND_KEY
    display = getattr(project, 'display', None)
    override = display.get(RUN_WIND_KEY) if isinstance(display, dict) else None
    override = override if isinstance(override, dict) else _metadata_wind_override(run_metadata)
    if override is None:
        return dict(speed_m_s=spec['wind_speed'], from_deg=spec['wind_from_deg'], model=STEADY_WIND_MODEL), None
    gust = dict(override.get('gust') or {})
    wind = dict(speed_m_s=override.get('effective_speed_m_s'), from_deg=spec['wind_from_deg'], project_speed_m_s=override.get('project_speed_m_s'),
                project_wind_ignored=override.get('project_wind_ignored'), override=OVERRIDE_LABEL, model=GUST_WIND_MODEL.format(model=gust.get('model')),
                gust=gust, validity_class=override.get('validity_class'), source=override.get('source'))
    labels = dict(override.get('labels') or {}, validity_label=override.get('validity_label'))
    return wind, labels


def _spec_entry(spec, ratio=None):
    out = dict(id=spec.id, name=f'{spec.manufacturer} {spec.model}'.strip(), source=spec.source)
    if ratio is not None:
        out['ratio'] = ratio
    status = getattr(spec, 'status', None)
    if status:
        out['status'] = status
    return out


def _run_context_metadata(payload, run_metadata, record, project=None, ran=None):
    """Add the run's model / estimator labels; for an ADVANCED run replace the drive entries by the drivetrain that ran."""
    from . import run_context as rc
    payload.update(rc.export_fields(run_metadata))
    if rc.uses_fixture_motor(record, run_metadata):
        payload['fixture_motor_damping_note'] = rc.damping_note()
    if not rc.is_advanced_run(run_metadata):
        return payload
    drv = rc.advanced_drivetrain(run_metadata, record, project=project, ran=ran)
    payload['design_record_drive'] = (rc.DRIVE_NOT_RECORDED if ran is rc.UNRECORDED else
                                      dict(az_motor=payload['az_motor'], el_motor=payload['el_motor'], az_gearbox=payload['az_gearbox'],
                                           el_gearbox=payload['el_gearbox'], status='HISTORICAL design record / fixture — NOT necessarily the drive that ran '
                                           '(see az_motor / el_motor / az_gearbox / el_gearbox for the ADVANCED per-axis drivetrain)'))
    for a in ('az', 'el'):
        payload[f'{a}_motor'] = dict(_spec_entry(drv[a]['motor']), binding=drv[a]['motor_source'])
        payload[f'{a}_gearbox'] = dict(_spec_entry(drv[a]['gearbox'], drv[a]['ratio']), binding=drv[a]['gear_source'])
    payload['component_provenance'] = {'az_motor': drv['az']['motor'].source, 'el_motor': drv['el']['motor'].source,
                                       'az_gearbox': drv['az']['gearbox'].source, 'el_gearbox': drv['el']['gearbox'].source}
    adv = run_metadata.get('advanced') or {}
    payload['controller'] = dict(label=adv.get('controller_label'),
                                 per_axis_design={a: ((adv.get('rotor_binding') or {}).get(a) or {}).get('controller_design') for a in ('az', 'el')},
                                 record_controller=(record or {}).get('controller'),
                                 status='ADVANCED controller hooks of the run (record gains apply only where HISTORICAL_PID kept)')
    payload['rotor_inertia_binding'] = rc.rotor_binding_text(run_metadata)
    payload['advanced_capacity'] = {k: v for k, v in rc._capacity_from(drv, rc.drive_label(drv)).items()}
    payload['gear_efficiency_note'] = rc.EFFICIENCY_NOTE
    payload['advanced_identity'] = run_metadata.get('identity') or (run_metadata.get('identities') or {}).get('advanced')
    return payload


def _record_status(record):
    """Status of the drive actually installed (an unverified / failing design is labelled as such, also for old records)."""
    if not record:
        return 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION'
    from .apply import record_status
    return record_status(record)


def export_rows(path, rows, project, spec, run_metadata=None, ran=None):
    """Experiment CSV with the drive-design channels. Availability is the constant continuous capacity
    of the installed drive (DERIVED); unavailable channels are not faked (left out, not zeroed).
    run_metadata (DRIVE DESIGN panel): appends run_context.EXPORT_EXTRA_COLUMNS (model_mode, estimator kind, ground-truth
    flag + 'DIAGNOSTIC ONLY — NOT A SENSOR' label) and, for an ADVANCED run, writes the availability of the per-axis drivetrain
    that ran (refused with the stated reason when it cannot be established). None = legacy columns, unchanged. ran = run_context.drive_of_run: the availability of
    that drive."""
    extra = None; header = list(EXPORT_COLUMNS)
    if run_metadata is None:
        cap = capacity(project)
    else:
        from . import run_context as rc
        cap = rc.capacity_for_run(project, run_metadata, rows, ran=ran)
        if cap.get('refused'):
            raise rc.AdvancedRunRefused('EXPORT REFUSED: ' + cap['refused'])
        fields = rc.export_fields(run_metadata, rows); extra = lambda r: rc.row_extra(r, fields)
        header += rc.EXPORT_EXTRA_COLUMNS
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.writer(fh); w.writerow(header)
        for r in rows:
            w.writerow([r.get('time_s'), r.get('vessel_roll_rad'), r.get('vessel_pitch_rad'), r.get('vessel_yaw_rad'), r.get('target_azimuth_rad'),
                        r.get('antenna_azimuth_rad'), r.get('target_elevation_rad'), r.get('antenna_elevation_rad'), r.get('pointing_error_deg'),
                        r.get('az_joint_required_torque_Nm'), cap['az_available_Nm'], r.get('el_joint_required_torque_Nm'), cap['el_available_Nm'],
                        r.get('az_motor_current_A'), r.get('el_motor_current_A'),
                        int(bool(r.get('az_current_limit_active')) or bool(r.get('az_voltage_saturated'))), int(bool(r.get('el_current_limit_active')) or bool(r.get('el_voltage_saturated'))),
                        int(bool(r.get('az_limit_hit'))), int(bool(r.get('el_limit_hit'))), r.get('wind_speed_mps'), spec['wind_from_deg']]
                       + ([] if extra is None else extra(r)))
    return path


def export_experiment(folder, comparison):
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=True)
    spec = comparison['spec']; ran = comparison.get('run_projects') or {}
    export_rows(folder/'baseline_drive.csv', comparison['baseline_rows'], ran.get('baseline') or project_for_spec(spec, None), spec)
    record = comparison['metadata']['candidate']['drive_design']
    export_rows(folder/'candidate_drive.csv', comparison['candidate_rows'], ran.get('candidate') or project_for_spec(spec, record), spec)
    summary = {k: v for k, v in comparison.items() if k not in ('baseline_rows', 'candidate_rows', 'run_projects')}
    summary['spec'] = _spec_payload(spec)
    (folder/'experiment.json').write_text(json.dumps(summary, indent=2, default=str), encoding='utf-8')
    return folder

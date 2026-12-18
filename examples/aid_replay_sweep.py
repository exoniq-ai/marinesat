"""Offline sweep of the simulated attitude aid.  RESEARCH / SYNTHETIC AID: see LABEL below; no good cell is selected.

Why offline: vessel motion is one-way prescribed and the command error does not depend on the antenna (outputs/phase2_20261101/docs/
ROOT_CAUSE.md §0), so the 100 Hz command path can be replayed from the motion alone.  replay() drives the production AttitudeHook,
SimulatedGnssReceiver and SensorAidedEstimator; only the IMU samples are taken from the stored stream.  tests/test_sensor_aid.py
checks the result against a closed-loop run (<= 1e-9 deg).

  stream_from_scenario(scenario, duration_s, dt)   100 Hz motion, IMU, LOS arrays (the same IMU draws as the closed loop)
  replay(stream, spec)                             (N, 3) roll, pitch, yaw
  command_error_deg(stream, rpy)                   the attitude_command_error_deg column, vectorised

Grid (6 tilt parameters, exact-yaw arm)  rate {1,5,10,20} Hz x sigma {.01,.05,.1,.2} m/s x delay {0,20,50,100,200} ms x GM {0,.02@60} x
omega_a {1,2,4} rad/s x tau {5,10,20} s.  Heading (M2, tilt = OPT/MID/PESS)  bias {0,.1,.25,.5,1} deg x noise {0,.05,.2} deg x {1,10} Hz.
Scenarios  HIGHEST + 20 m/s 60 s;  ROUGH + COURSE CHANGE 120 s;  MODERATE + 14 m/s FROM 225 deg 20 s on the user's project.

Usage: python -X utf8 examples/aid_replay_sweep.py [--workers 6] [--smoke]

CONSTANTS
  | name             | value  | status                                                                                     |
  | REQUIREMENT_DEG  | 0.25   | pointing requirement of the user's case (REQ 0.25 deg, outputs/phase3_20261104/u2), a user value |
  | NOMINAL_EL_DEG   | 46.34  | nominal target elevation, ROOT_CAUSE.md header; the stream's own LOS is reported beside it |
  | SETTLED_FROM_S   | 10.    | ASSUMED reporting window start (2 x tau = 5 s); full-run numbers are always reported too    |
  | HEADING_TAU_S    | 5.     | ASSUMED — no data; same value as the tilt corner                                           |
  | SWEEP_SEED       | 1      | synthetic noise seed of every grid cell (common random numbers)                            |
  | CORNER_SEEDS     | 1..5   | synthetic seeds of the corner rows                                                         |
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from marine_sat_sim.advanced import estimator as E
from marine_sat_sim.advanced import sensor_aid as A

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'outputs'/'phase3_20261104'/'aid_sweep'
USER_PROJECT = ROOT/'outputs'/'master_20261031'/'m1_drive'/'design_project.json'
LABEL = A.RESEARCH_LABEL
REQUIREMENT_DEG = .25
NOMINAL_EL_DEG = 46.34
SETTLED_FROM_S = 10.
HEADING_TAU_S = 5.
SWEEP_SEED = 1
CORNER_SEEDS = (1, 2, 3, 4, 5)
D = math.radians
COURSE = dict(type='COURSE CHANGE', initial_heading_rad=D(70.), target_heading_rad=D(110.), rate_rad_s=D(5.), start_s=1.)
SCENARIOS = dict(HIGHEST_20MS_60S=dict(sea='HIGHEST', wind=20., wind_from=225., maneuver=None, duration_s=60., user_project=False),
                 ROUGH_COURSE_120S=dict(sea='ROUGH', wind=20., wind_from=225., maneuver=COURSE, duration_s=120., user_project=False),
                 USER_MODERATE_14MS_225_20S=dict(sea='MODERATE', wind=14., wind_from=225., maneuver=None, duration_s=20., user_project=True))
GRID = dict(rate_hz=(1., 5., 10., 20.), noise_std_m_s=(.01, .05, .1, .2), delay_s=(0., .02, .05, .1, .2), gm=((0., None), (.02, 60.)),
            omega_a_rad_s=(1., 2., 4.), tau_s=(5., 10., 20.))
HEADING_GRID = dict(bias_deg=(0., .1, .25, .5, 1.), noise_std_deg=(0., .05, .2), rate_hz=(1., 10.))
SMOKE_GRID = dict(rate_hz=(10.,), noise_std_m_s=(.05,), delay_s=(.05,), gm=((0., None),), omega_a_rad_s=(2.,), tau_s=(5.,))
SMOKE_HEADING_GRID = dict(bias_deg=(.5,), noise_std_deg=(.05,), rate_hz=(10.,))


# ------------------------------------------------------------------------------------------------ stream
def build_scenario_for(cfg):
    """Scenario + project of a SCENARIOS entry (cfg may also name another project via base_project)."""
    from marine_sat_sim.application.project import load_project
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.drive_design import experiment as ex
    base = load_project(USER_PROJECT) if cfg.get('user_project') else cfg.get('base_project')
    spec = ex.scenario_spec(cfg['sea'], cfg['wind'], cfg['wind_from'], cfg['maneuver'], cfg['duration_s'])
    p = ex.project_for_spec(spec, None, base)
    return build_scenario(p), p


def stream_from_scenario(s, duration_s, dt):
    """Exact 100 Hz replay of what the control tick feeds the hook: scenario.py::sample_and_control, one IMU draw per tick."""
    ticks = int(round(duration_s/dt))
    rows = range(0, ticks+1, s.sensor_ticks)
    n = len(rows)
    out = dict(t=np.empty(n), state=np.empty((n, 12)), rhs=np.empty((n, 12)), gyro=np.empty((n, 3)), f=np.empty((n, 3)), imu_t=np.empty(n),
               hist_roll=np.empty(n), hist_pitch=np.empty(n), los=np.empty((n, 3)), visible=np.empty(n, bool))
    installed = getattr(s, 'installed_imu', None)
    for k, tick in enumerate(rows):
        t = tick*dt
        st, dv = s.motion.sample(t)
        state = s.initial_state.copy(); state[:12] = st
        m = (installed.sample(t, state, dv) if installed is not None
             else s.imu.sample(t, st[3:6], st[9:12], dv[6:9]+np.cross(st[9:12], st[6:9])))
        los, _, visible = s.geometry(state, t)
        out['t'][k], out['imu_t'][k] = t, m.time_s
        out['state'][k], out['rhs'][k] = st, dv
        out['gyro'][k], out['f'][k] = m.measured_gyro, m.measured_specific_force
        out['hist_roll'][k], out['hist_pitch'][k] = m.roll, m.pitch
        out['los'][k], out['visible'][k] = los, visible
    out.update(pedestal=np.asarray(s.pedestal.rotation, float), dt=np.float64(dt), sensor_ticks=np.int64(s.sensor_ticks))
    if installed is not None:
        out.update(imu_rotation=np.asarray(installed.rotation, float), imu_position=np.asarray(installed.installation.position_m, float))
    return out


class _ImuView:
    __slots__ = ('time_s', 'measured_gyro', 'measured_specific_force', 'roll', 'pitch')


def _stub(stream):
    stub = SimpleNamespace(sensor_ticks=int(stream['sensor_ticks']))
    if 'imu_rotation' in stream:
        stub.installed_imu = SimpleNamespace(rotation=stream['imu_rotation'], installation=SimpleNamespace(position_m=stream['imu_position']))
    return stub


def replay(stream, spec):
    """(N, 3) roll, pitch, yaw from the production hook.  The truth arrays reach only the receiver and the diagnostic columns."""
    spec = spec.model_copy(update=dict(ideal_command_columns=False))
    hook = E.make_attitude_hook(spec, _stub(stream), float(stream['dt']))
    t, state, rhs, gyro, f, imu_t = (stream[k] for k in ('t', 'state', 'rhs', 'gyro', 'f', 'imu_t'))
    roll, pitch = stream['hist_roll'], stream['hist_pitch']
    out = np.empty((t.size, 3)); imu = _ImuView()
    for k in range(t.size):
        imu.time_s, imu.measured_gyro, imu.measured_specific_force, imu.roll, imu.pitch = imu_t[k], gyro[k], f[k], roll[k], pitch[k]
        out[k] = hook.attitude(float(t[k]), state[k], rhs[k], imu)
    return out


def _boresight(stream, rpy):
    """_bore(az_el(P^T R(rpy)^T los)), vectorised; R = Rz Ry Rx."""
    los = stream['los']
    sr, cr = np.sin(rpy[:, 0]), np.cos(rpy[:, 0]); sp, cp = np.sin(rpy[:, 1]), np.cos(rpy[:, 1]); sy, cy = np.sin(rpy[:, 2]), np.cos(rpy[:, 2])
    x = cy*los[:, 0]+sy*los[:, 1]; y = -sy*los[:, 0]+cy*los[:, 1]; z = los[:, 2]
    x, z = cp*x-sp*z, sp*x+cp*z
    y, z = cr*y+sr*z, -sr*y+cr*z
    v = np.column_stack((x, y, z))@np.asarray(stream['pedestal'], float)     # (P^T v)^T = v^T P
    az, el = np.arctan2(v[:, 1], v[:, 0]), np.arctan2(-v[:, 2], np.hypot(v[:, 0], v[:, 1]))
    return np.column_stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), -np.sin(el)))


def command_error_deg(stream, rpy):
    """The estimator.py attitude_command_error_deg formula on arrays: angle between estimated-command and truth-command boresight."""
    a = _boresight(stream, rpy); b = _boresight(stream, stream['state'][:, 3:6])
    c = np.sum(a*b, axis=1)/(np.linalg.norm(a, axis=1)*np.linalg.norm(b, axis=1))
    return np.degrees(np.arccos(np.clip(c, -1., 1.)))


def _wrap(a):
    return (a+np.pi) % (2*np.pi)-np.pi


def _rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def metrics(stream, rpy):
    err = command_error_deg(stream, rpy)
    settled = stream['t'] >= SETTLED_FROM_S
    if not settled.any():
        settled = np.ones(err.size, bool)
    truth = stream['state'][:, 3:6]
    e = np.degrees(_wrap(rpy-truth))
    return dict(cmd_rms_deg=_rms(err), cmd_p95_deg=float(np.percentile(err, 95.)), cmd_max_deg=float(err.max()),
                cmd_rms_settled_deg=_rms(err[settled]), cmd_max_settled_deg=float(err[settled].max()),
                within_req_settled=float(np.mean(err[settled] <= REQUIREMENT_DEG)),
                roll_rms_deg=_rms(e[:, 0]), pitch_rms_deg=_rms(e[:, 1]), yaw_rms_deg=_rms(e[:, 2]))


# ------------------------------------------------------------------------------------------------ specifications
def tilt_cell_spec(rate_hz, noise_std_m_s, delay_s, gm, omega_a_rad_s, tau_s, heading=None, seed=SWEEP_SEED):
    v = A.VelocityAidSpec(rate_hz=rate_hz, noise_std_m_s=noise_std_m_s, delay_s=delay_s, omega_a_rad_s=omega_a_rad_s, gm_std_m_s=gm[0], gm_tau_s=gm[1])
    return E.sensor_aided_spec(A.SensorAidSpec(corner='SWEEP', velocity=v, heading=heading, seed=seed), tau_s=tau_s)


def m0_spec(tau_s):
    return E.EstimatorSpec(kind='AIDED_CF', tau_s=tau_s, accel_aid='NONE', init='ACCELEROMETER')


def corner_spec(corner, seed, heading=None):
    return E.sensor_aided_spec(A.aid_corner(corner, seed=seed, heading=heading), tau_s=A.CORNER_TAU_S)


def heading_spec(bias_deg, noise_std_deg, rate_hz):
    return A.HeadingAidSpec(rate_hz=rate_hz, bias_deg=bias_deg, noise_std_deg=noise_std_deg, tau_s=HEADING_TAU_S)


def jobs_for(grid, heading_grid):
    """[(group, cell dict, EstimatorSpec dump)] for one scenario."""
    jobs = [('historical', dict(), E.EstimatorSpec())]
    for tau in sorted(set(grid['tau_s'])|{5.}):
        jobs.append(('m0', dict(tau_s=tau), m0_spec(tau)))
    jobs.append(('ideal', dict(tau_s=5., eps=.1), E.EstimatorSpec(kind='AIDED_CF', tau_s=5., accel_aid_error_fraction=.1)))
    jobs.append(('ideal', dict(tau_s=5., eps=0.), E.EstimatorSpec(kind='AIDED_CF', tau_s=5., accel_aid_error_fraction=0.)))
    for corner, seed in itertools.product(A.AID_CORNERS, CORNER_SEEDS):
        jobs.append(('corner', dict(corner=corner, seed=seed), corner_spec(corner, seed)))
    for values in itertools.product(*grid.values()):
        cell = dict(zip(grid, values))
        jobs.append(('tilt', dict(cell, gm_std_m_s=cell['gm'][0], gm_tau_s=cell['gm'][1]), tilt_cell_spec(**cell)))
    for corner, (bias, noise, rate) in itertools.product(A.AID_CORNERS, itertools.product(*heading_grid.values())):
        cell = dict(corner=corner, bias_deg=bias, noise_std_deg=noise, rate_hz=rate)
        jobs.append(('heading', cell, corner_spec(corner, SWEEP_SEED, heading_spec(bias, noise, rate))))
    return jobs


# ------------------------------------------------------------------------------------------------ worker
_STREAMS = None


def _load_streams(folder):
    global _STREAMS
    _STREAMS = {key: dict(np.load(Path(folder)/f'{key}.npz')) for key in SCENARIOS}


def _run_job(job):
    key, index, group, cell, spec_data = job
    m = metrics(_STREAMS[key], replay(_STREAMS[key], E.EstimatorSpec.model_validate(spec_data)))
    return key, index, dict(group=group, **cell, **m)


# ------------------------------------------------------------------------------------------------ analysis
def _stats(values):
    a = np.asarray(values, float)
    return dict(n=int(a.size), median=float(np.median(a)), mean=float(a.mean()), min=float(a.min()), max=float(a.max()))


def marginals(cells, baseline_by_tau, grid):
    """Per parameter value: command-error RMS over the other parameters, and the share of cells better than M0 at the same tau."""
    out = {}
    for name in grid:
        key = 'gm_std_m_s' if name == 'gm' else name
        rows = []
        for value in sorted({c[key] for c in cells}):
            subset = [c for c in cells if c[key] == value]
            ratio = [c['cmd_rms_deg']/baseline_by_tau[c['tau_s']]['cmd_rms_deg'] for c in subset]
            rows.append(dict(value=value, cmd_rms_deg=_stats([c['cmd_rms_deg'] for c in subset]),
                             cmd_rms_settled_deg=_stats([c['cmd_rms_settled_deg'] for c in subset]),
                             m1_over_m0=_stats(ratio), better_than_m0_fraction=float(np.mean(np.asarray(ratio) < 1.))))
        out[key] = rows
    return out


def lag_residual(tp_s, omega_a, delay_s):
    """|1 - H| at the sea peak: H = exp(-s d) w^2/(s + w)^2 is the a_n path (alpha-beta low-pass + delay, sampling hold ignored).
    The share of the wave acceleration M1 leaves in f_comp; the tilt filter then attenuates it exactly as it does in M0."""
    s = 2j*math.pi/tp_s
    return abs(1-np.exp(-s*delay_s)*omega_a**2/(s+omega_a)**2)


def summarise(key, cfg, stream, rows):
    groups = {}
    for r in rows:
        groups.setdefault(r.pop('group'), []).append(r)
    m0 = {r['tau_s']: r for r in groups['m0']}
    historical = groups['historical'][0]
    tilt = groups.get('tilt', [])
    ratios = [c['cmd_rms_deg']/m0[c['tau_s']]['cmd_rms_deg'] for c in tilt]
    worst = max(tilt, key=lambda c: c['cmd_rms_deg']) if tilt else None
    worst_ratio = max(tilt, key=lambda c: c['cmd_rms_deg']/m0[c['tau_s']]['cmd_rms_deg']) if tilt else None
    corners = {}
    for name in A.AID_CORNERS:
        subset = [c for c in groups['corner'] if c['corner'] == name]
        corners[name] = dict(seeds=len(subset), cmd_rms_deg=_stats([c['cmd_rms_deg'] for c in subset]),
                             cmd_max_deg=_stats([c['cmd_max_deg'] for c in subset]),
                             cmd_rms_settled_deg=_stats([c['cmd_rms_settled_deg'] for c in subset]),
                             within_req_settled=_stats([c['within_req_settled'] for c in subset]),
                             over_m0=_stats([c['cmd_rms_deg']/m0[5.]['cmd_rms_deg'] for c in subset]),
                             over_historical=_stats([c['cmd_rms_deg']/historical['cmd_rms_deg'] for c in subset]))
    los_el = np.degrees(np.arcsin(-stream['los'][:, 2]/np.linalg.norm(stream['los'], axis=1)))
    truth = stream['state'][:, 3:6]
    pure = {}
    for bias in HEADING_GRID['bias_deg']:
        rpy = truth.copy(); rpy[:, 2] += D(bias)
        err = command_error_deg(stream, rpy)
        pure[str(bias)] = dict(rms=_rms(err), min=float(err.min()), max=float(err.max()), within_req=float(np.mean(err <= REQUIREMENT_DEG)))
    heading_rows = groups.get('heading', [])
    bound = dict(formula='bias x cos(el)', nominal_el_deg=NOMINAL_EL_DEG, predicted_0p5_deg=.5*math.cos(D(NOMINAL_EL_DEG)),
                 requirement_deg=REQUIREMENT_DEG, largest_bias_within_requirement_deg=REQUIREMENT_DEG/math.cos(D(NOMINAL_EL_DEG)),
                 stream_los_el_deg=dict(mean=float(los_el.mean()), min=float(los_el.min()), max=float(los_el.max())),
                 truth_tilt_plus_yaw_bias=pure)
    tp = float(stream['tp_s'])
    lag = [dict(omega_a_rad_s=w, delay_s=d, residual=float(lag_residual(tp, w, d))) for w in GRID['omega_a_rad_s'] for d in (0., .05, .2)]
    return dict(scenario={k: v for k, v in cfg.items() if k != 'base_project'}, ticks=int(stream['t'].size), tp_s=tp, a_n_lag_residual=lag,
                satellite_visible_fraction=float(np.mean(stream['visible'])), historical=historical, m0=[m0[t] for t in sorted(m0)],
                ideal_diagnostic=groups['ideal'], corners=corners, corner_rows=groups['corner'],
                tilt_summary=(None if not tilt else dict(cells=len(tilt), cmd_rms_deg=_stats([c['cmd_rms_deg'] for c in tilt]),
                                                         m1_over_m0=_stats(ratios), better_than_m0_fraction=float(np.mean(np.asarray(ratios) < 1.)),
                                                         better_than_historical_fraction=float(np.mean([c['cmd_rms_deg'] < historical['cmd_rms_deg'] for c in tilt])))),
                worst_cell=worst, worst_ratio_cell=None if worst_ratio is None else dict(worst_ratio, over_m0=worst_ratio['cmd_rms_deg']/m0[worst_ratio['tau_s']]['cmd_rms_deg']),
                marginals=marginals(tilt, m0, GRID) if tilt else {}, heading_rows=heading_rows, heading_bound=bound, tilt_cells=tilt)


def _f(x, digits=3):
    return f'{x:.{digits}f}'


def report_md(result):
    L = ['# Attitude aid replay sweep', '', f'**{LABEL}**', '',
         'Offline replay of the command path (vessel motion one-way, command error independent of the antenna). No good cell is selected; '
         'corners are synthetic bounds, not a design point.', '',
         '- `AIDED_CF` rows with an aid are **' + E.IDEAL_AID_LABEL + '**.',
         f'- M0 = `AIDED_CF`, `accel_aid=NONE`, `init=ACCELEROMETER`: tilt reads no truth. M1 = `SENSOR_AIDED_CF`, exact-yaw arm ({A.EXACT_YAW_LABEL}). '
         f'M2 = `SENSOR_AIDED_CF` with heading ({A.HEADING_YAW_LABEL}).',
         f'- LOS: {A.LOS_LABEL}.', f'- Receiver: {A.PRESTART_LABEL}; {A.VELOCITY_POINT_LABEL}; {A.BAND_OFF_LABEL}.',
         f'- sigma_v 0.05 m/s: {A.SIGMA_V_RECORD_LABEL}. Every other rate, sigma, delay, GM and omega_a value: {A.NO_DATA_LABEL}.',
         f'- Heading 0.5 deg: {A.HEADING_RECORD_LABEL}. Heading tau {HEADING_TAU_S:g} s and heading delay 0: ASSUMED, not swept (delay 0 is optimistic in a turn).',
         f'- Noise: one seed per grid cell (seed {SWEEP_SEED}, common random numbers); corners over {len(CORNER_SEEDS)} seeds. IMU stream = the scenario IMU draws.',
         f'- `settled` = t >= {SETTLED_FROM_S:g} s (ASSUMED reporting window). Requirement {REQUIREMENT_DEG:g} deg: user case value.',
         '- The fixture IMU has gyro bias 0, so a long tau is not penalised here; a real gyro would be. Read the tau curve with that in mind.',
         '- Runs start at t = 0 from raw accelerometer tilt with no warm-up: at tau 20 s most of the 20 s scenario is still start-up.', '']
    for key, r in result['scenarios'].items():
        h = r['historical']
        L += [f'## {key}', '', f"Ticks {r['ticks']} at 100 Hz; satellite visible {r['satellite_visible_fraction']*100:.1f} %.", '',
              '| arm | cmd RMS deg | p95 | max | settled RMS | within req (settled) | roll RMS | pitch RMS |', '|---|---|---|---|---|---|---|---|',
              f"| HISTORICAL_CF | {_f(h['cmd_rms_deg'])} | {_f(h['cmd_p95_deg'])} | {_f(h['cmd_max_deg'])} | {_f(h['cmd_rms_settled_deg'])} | {h['within_req_settled']*100:.1f} % | {_f(h['roll_rms_deg'])} | {_f(h['pitch_rms_deg'])} |"]
        for m in r['m0']:
            L.append(f"| M0 tau {m['tau_s']:g} | {_f(m['cmd_rms_deg'])} | {_f(m['cmd_p95_deg'])} | {_f(m['cmd_max_deg'])} | {_f(m['cmd_rms_settled_deg'])} | {m['within_req_settled']*100:.1f} % | {_f(m['roll_rms_deg'])} | {_f(m['pitch_rms_deg'])} |")
        for m in r['ideal_diagnostic']:
            L.append(f"| IDEAL aid eps {m['eps']:g} tau {m['tau_s']:g} (diagnostic) | {_f(m['cmd_rms_deg'])} | {_f(m['cmd_p95_deg'])} | {_f(m['cmd_max_deg'])} | {_f(m['cmd_rms_settled_deg'])} | {m['within_req_settled']*100:.1f} % | {_f(m['roll_rms_deg'])} | {_f(m['pitch_rms_deg'])} |")
        L += ['', f'Corners (M1, tau {A.CORNER_TAU_S:g} s, omega_a {A.CORNER_OMEGA_A:g} rad/s, {len(CORNER_SEEDS)} seeds; synthetic bounds):', '',
              '| corner | cmd RMS mean (min..max) | cmd max mean | settled RMS mean | within req mean | RMS / M0 tau 5 | RMS / HISTORICAL |', '|---|---|---|---|---|---|---|']
        for name, c in r['corners'].items():
            tag = f' ({A.SIGMA_V_RECORD_LABEL})' if name == 'MID' else ''
            L.append(f"| {name}{tag} | {_f(c['cmd_rms_deg']['mean'])} ({_f(c['cmd_rms_deg']['min'])}..{_f(c['cmd_rms_deg']['max'])}) | {_f(c['cmd_max_deg']['mean'])} | {_f(c['cmd_rms_settled_deg']['mean'])} | {c['within_req_settled']['mean']*100:.1f} % | {_f(c['over_m0']['mean'])} | {_f(c['over_historical']['mean'])} |")
        s = r['tilt_summary']
        if s:
            w, wr = r['worst_cell'], r['worst_ratio_cell']
            L += ['', f"Grid: {s['cells']} cells. cmd RMS median {_f(s['cmd_rms_deg']['median'])}, range {_f(s['cmd_rms_deg']['min'])}..{_f(s['cmd_rms_deg']['max'])} deg. "
                      f"M1/M0 (same tau) median {_f(s['m1_over_m0']['median'])}, range {_f(s['m1_over_m0']['min'])}..{_f(s['m1_over_m0']['max'])}. "
                      f"Better than M0 in {s['better_than_m0_fraction']*100:.1f} % of cells; better than HISTORICAL in {s['better_than_historical_fraction']*100:.1f} %.",
                  f"Worst cell by RMS: {_f(w['cmd_rms_deg'])} deg (max {_f(w['cmd_max_deg'])}) at {w['rate_hz']:g} Hz, sigma {w['noise_std_m_s']:g}, delay {w['delay_s']*1e3:g} ms, GM {w['gm_std_m_s']:g}, omega_a {w['omega_a_rad_s']:g}, tau {w['tau_s']:g}.",
                  f"Worst cell by M1/M0: {_f(wr['over_m0'])} ({_f(wr['cmd_rms_deg'])} deg) at {wr['rate_hz']:g} Hz, sigma {wr['noise_std_m_s']:g}, delay {wr['delay_s']*1e3:g} ms, GM {wr['gm_std_m_s']:g}, omega_a {wr['omega_a_rad_s']:g}, tau {wr['tau_s']:g}.",
                  '', 'Marginal curves (cmd RMS deg over the other parameters; M1/M0 at the same tau):', '',
                  '| parameter | value | median | min | max | M1/M0 median | better than M0 |', '|---|---|---|---|---|---|---|']
            for name, rows in r['marginals'].items():
                for row in rows:
                    c = row['cmd_rms_deg']
                    note = f' ({A.SIGMA_V_RECORD_LABEL})' if name == 'noise_std_m_s' and row['value'] == A.SIGMA_V_RECORD_M_S else ''
                    L.append(f"| {name} | {row['value']:g}{note} | {_f(c['median'])} | {_f(c['min'])} | {_f(c['max'])} | {_f(row['m1_over_m0']['median'])} | {row['better_than_m0_fraction']*100:.0f} % |")
        b = r['heading_bound']
        L += ['', f"a_n lag, analytic: share of the wave acceleration left in f_comp at the sea peak (Tp {r['tp_s']:g} s): "
              + ', '.join(f"omega_a {x['omega_a_rad_s']:g} delay {x['delay_s']*1e3:g} ms {x['residual']:.2f}" for x in r['a_n_lag_residual']) + '.']
        L += ['', 'Heading (M2): command error against heading bias (tilt corner; noise, rate below):', '',
              '| tilt corner | bias deg | noise deg | Hz | cmd RMS | max | settled RMS | within req (settled) | yaw RMS |', '|---|---|---|---|---|---|---|---|---|']
        for m in r['heading_rows']:
            L.append(f"| {m['corner']} | {m['bias_deg']:g} | {m['noise_std_deg']:g} | {m['rate_hz']:g} | {_f(m['cmd_rms_deg'])} | {_f(m['cmd_max_deg'])} | {_f(m['cmd_rms_settled_deg'])} | {m['within_req_settled']*100:.1f} % | {_f(m['yaw_rms_deg'])} |")
        p = b['truth_tilt_plus_yaw_bias']
        L += ['', f"Heading bound check, truth tilt + yaw bias only (no filter): LOS elevation {_f(b['stream_los_el_deg']['mean'], 2)} deg (range {_f(b['stream_los_el_deg']['min'], 2)}..{_f(b['stream_los_el_deg']['max'], 2)}).", '',
              '| bias deg | cmd RMS | min | max | within req |', '|---|---|---|---|---|']
        for bias, row in p.items():
            L.append(f"| {float(bias):g} | {_f(row['rms'])} | {_f(row['min'])} | {_f(row['max'])} | {row['within_req']*100:.1f} % |")
        L.append('')
    b = next(iter(result['scenarios'].values()))['heading_bound']
    L += ['## Heading limit', '',
          f"0.5 deg x cos({NOMINAL_EL_DEG} deg) = {b['predicted_0p5_deg']:.3f} deg > {REQUIREMENT_DEG:g} deg: a 0.5 deg heading error alone exceeds the requirement, so **no RF tracking claim** "
          f"at the record heading value. Bias must stay below {b['largest_bias_within_requirement_deg']:.3f} deg even with perfect tilt.", '']
    L += ['## Verdict', ''] + [f'- {line}' for line in result['verdict']] + ['', f'**{LABEL}**', '']
    return '\n'.join(L)


def verdict_lines(result):
    out = []
    for key, r in result['scenarios'].items():
        h, s = r['historical'], r['tilt_summary']
        m5 = next(m for m in r['m0'] if m['tau_s'] == 5.)
        c = r['corners']
        line = (f"{key}: HISTORICAL {h['cmd_rms_deg']:.3f}, M0 tau 5 {m5['cmd_rms_deg']:.3f}, M1 OPT/MID/PESS "
                f"{c['OPT']['cmd_rms_deg']['mean']:.3f}/{c['MID']['cmd_rms_deg']['mean']:.3f}/{c['PESS']['cmd_rms_deg']['mean']:.3f} deg RMS.")
        if s:
            line += f" M1 beats M0 in {s['better_than_m0_fraction']*100:.1f} % of {s['cells']} cells."
            if s['better_than_m0_fraction'] < 1.:
                line += ' M1 is NOT uniformly better than M0.'
            if s['m1_over_m0']['median'] >= 1.:
                line += f" Median M1/M0 {s['m1_over_m0']['median']:.2f}: the typical cell is no better than having no aid at all."
            met = sum(c['within_req_settled'] >= .999 for c in r['tilt_cells'])
            line += f" Command error alone (exact yaw, no tracking error) stays within {REQUIREMENT_DEG:g} deg on 99.9 % of settled samples in {met} of {s['cells']} cells."
        if c['MID']['over_m0']['mean'] >= 1.:
            line += ' At the MID corner M1 is no better than M0.'
        out.append(line)
        rows = [m for m in r['heading_rows'] if m['corner'] == 'MID' and m['noise_std_deg'] == .05 and m['rate_hz'] == 10.]
        if rows:
            out.append(f'{key}: M2 on the MID tilt corner (heading 10 Hz, noise 0.05 deg): '
                       + ', '.join(f"bias {m['bias_deg']:g} deg {m['cmd_rms_deg']:.3f} RMS / {m['within_req_settled']*100:.1f} % within" for m in rows) + '.')
    return out


# ------------------------------------------------------------------------------------------------ main
def build_streams(folder):
    folder = Path(folder); folder.mkdir(parents=True, exist_ok=True)
    streams = {}
    for key, cfg in SCENARIOS.items():
        path = folder/f'{key}.npz'
        if path.exists():
            streams[key] = dict(np.load(path)); print('stream cached', key, flush=True)
            continue
        t0 = time.time()
        s, p = build_scenario_for(cfg)
        streams[key] = stream_from_scenario(s, cfg['duration_s'], p.dt_s)
        streams[key]['tp_s'] = np.float64(next(c for c in p.graph.components if c.type == 'ocean').parameters['tp_s'])
        np.savez(path, **streams[key])
        print('stream built', key, round(time.time()-t0, 1), 's', flush=True)
    return streams


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--smoke', action='store_true')
    ap.add_argument('--cache', default=os.path.join(os.environ.get('TEMP', '.'), 'marinesat_aid_streams'))
    ap.add_argument('--out', default=str(OUT))
    ap.add_argument('--report-only', action='store_true', help='rewrite the verdict and AID_SWEEP.md from the stored aid_sweep.json')
    args = ap.parse_args()
    if args.report_only:
        path = Path(args.out)/'aid_sweep.json'
        result = json.loads(path.read_text(encoding='utf-8'))
        result['verdict'] = verdict_lines(result)
        path.write_text(json.dumps(result, indent=1, allow_nan=False, ensure_ascii=False), encoding='utf-8')
        (Path(args.out)/'AID_SWEEP.md').write_text(report_md(result), encoding='utf-8')
        return
    start = time.time()
    streams = build_streams(args.cache)
    grid, heading_grid = (SMOKE_GRID, SMOKE_HEADING_GRID) if args.smoke else (GRID, HEADING_GRID)
    jobs = []
    for key in SCENARIOS:
        jobs += [(key, i, group, cell, spec.model_dump(mode='json')) for i, (group, cell, spec) in enumerate(jobs_for(grid, heading_grid))]
    print('jobs', len(jobs), flush=True)
    rows = {key: {} for key in SCENARIOS}
    with ProcessPoolExecutor(max_workers=args.workers, initializer=_load_streams, initargs=(args.cache,)) as pool:
        for done, (key, index, row) in enumerate(pool.map(_run_job, jobs, chunksize=4), 1):
            rows[key][index] = row
            if done % 200 == 0 or done == len(jobs):
                print(f'{done}/{len(jobs)} {time.time()-start:.0f} s', flush=True)
    result = dict(label=LABEL, ideal_aid_label=E.IDEAL_AID_LABEL, grid={k: list(v) for k, v in grid.items()}, heading_grid={k: list(v) for k, v in heading_grid.items()},
                  corners=A.AID_CORNERS, corner_tau_s=A.CORNER_TAU_S, corner_omega_a_rad_s=A.CORNER_OMEGA_A, sigma_v_record_label=A.SIGMA_V_RECORD_LABEL,
                  no_data_label=A.NO_DATA_LABEL, heading_record_label=A.HEADING_RECORD_LABEL, band_label=A.BAND_OFF_LABEL, los_label=A.LOS_LABEL,
                  exact_yaw_label=A.EXACT_YAW_LABEL, heading_yaw_label=A.HEADING_YAW_LABEL, requirement_deg=REQUIREMENT_DEG, sweep_seed=SWEEP_SEED,
                  corner_seeds=list(CORNER_SEEDS), heading_tau_s=HEADING_TAU_S, settled_from_s=SETTLED_FROM_S, smoke=bool(args.smoke),
                  scenarios={key: summarise(key, SCENARIOS[key], streams[key], [rows[key][i] for i in sorted(rows[key])]) for key in SCENARIOS})
    result['verdict'] = verdict_lines(result)
    result['elapsed_s'] = time.time()-start
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    (out/'aid_sweep.json').write_text(json.dumps(result, indent=1, allow_nan=False, ensure_ascii=False), encoding='utf-8')
    (out/'AID_SWEEP.md').write_text(report_md(result), encoding='utf-8')
    for line in result['verdict']:
        print(line, flush=True)
    print('done', round(time.time()-start, 1), 's', flush=True)


if __name__ == '__main__':
    main()

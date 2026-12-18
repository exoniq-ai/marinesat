"""Figures 3-5 of the SoftwareX manuscript, drawn from the compact example results.

Usage:  python make_figures.py [RESULTS_DIR]        (default: results/ next to this file)

Reads results/<example>/summary.json and telemetry_50Hz.csv written by softwarex_examples.py and
collect_results.py, and writes fig3_geo_run, fig4_experiment and fig5_leo_pass (.png, 300 dpi, and .pdf)
next to this file. It also writes numbers.json: every value quoted in Section 3 of the manuscript.

Colour follows the quantity in every panel: black = true geometry or motion, orange (dashed) = what the
controller is given (measurement, command), blue = what the pedestal does. Colours are the first slots of a
colour-vision-checked categorical palette; line style and marker shape repeat the distinction for print.
"""
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy import stats

HERE = Path(__file__).resolve().parent
RESULTS = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / 'results'
INK, MUTED, GRID = '#191919', '#666666', '#e3e3e3'
BLUE, ORANGE, AQUA = '#257de0', '#f47230', '#00b894'
DEG = 180.0 / math.pi
SETTLE_S = 2.0

plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 8, 'axes.labelsize': 8, 'axes.titlesize': 8, 'legend.fontsize': 7.2,
    'xtick.labelsize': 7.5, 'ytick.labelsize': 7.5, 'axes.edgecolor': MUTED, 'axes.labelcolor': INK,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.linewidth': 0.6, 'axes.spines.top': False,
    'axes.spines.right': False, 'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.5, 'pdf.fonttype': 42,
    'legend.frameon': False, 'lines.linewidth': 1.2})


def unpaired_ci95_width(a, b):
    """Width of the 95% two-sample (equal n, pooled variance) Student-t interval of mean(b) - mean(a)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = len(a)
    sp = math.sqrt((a.var(ddof=1) + b.var(ddof=1)) / 2.0)
    return 2.0 * stats.t.ppf(0.975, 2 * n - 2) * sp * math.sqrt(2.0 / n)


def summary(tag):
    return json.loads((RESULTS / tag / 'summary.json').read_text(encoding='utf-8'))


def telemetry(tag):
    with (RESULTS / tag / 'telemetry_50Hz.csv').open(newline='', encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))

    def column(name):
        def value(text):
            if text in ('True', 'False'):
                return float(text == 'True')
            try:
                return float(text)
            except ValueError:
                return float('nan')
        return np.array([value(row[name]) for row in rows])
    return column


def unit(az_deg, el_deg):
    az, el = np.radians(az_deg), np.radians(el_deg)
    return np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], axis=1)


def angle(a, b):
    return np.degrees(np.arccos(np.clip(np.sum(a * b, axis=1), -1.0, 1.0)))


def rotation(roll_deg, pitch_deg, yaw_deg):
    """Body-to-navigation rotation matrices (z-y-x Euler angles), one per sample."""
    r, p, y = np.radians(roll_deg), np.radians(pitch_deg), np.radians(yaw_deg)
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]]).transpose(2, 0, 1)


def down_unit(az_deg, el_deg):
    """Unit vector for azimuth/elevation in a frame whose third axis points down (as the simulator's deck frame)."""
    v = unit(az_deg, el_deg)
    v[:, 2] *= -1.0
    return v


def counterfactual_commands(c):
    """Directions the baseline command law would produce from the same line of sight with other attitude inputs.

    The law turns the line of sight into pedestal axes using measured roll and pitch and the true heading. Rebuilding it
    from the logged inertial-unit angles must reproduce the logged command (check value); assuming a level deck instead
    (roll = pitch = 0) gives the command error that no tilt compensation at all would cause."""
    los = np.einsum('kij,kj->ki', rotation(c['roll'], c['pitch'], c['yaw']), down_unit(c['ta'], c['te']))
    zero = np.zeros_like(c['roll'])
    measured = np.einsum('kji,kj->ki', rotation(c['imu_roll'], c['imu_pitch'], c['yaw']), los)
    level = np.einsum('kji,kj->ki', rotation(zero, zero, c['yaw']), los)
    truth = down_unit(c['ta'], c['te'])
    return angle(measured, down_unit(c['ca'], c['ce'])), angle(level, truth)


def drive_limits(tag):
    """Voltage, current and axis-speed limits of the default project, read from the stored experiment definition."""
    found = {}

    def walk(node):
        if isinstance(node, dict):
            if node.get('id') in ('drive', 'gearbox') and isinstance(node.get('parameters'), dict):
                found[node['id']] = node['parameters']
            for value in node.values():
                walk(value)
        elif isinstance(node, list):
            for value in node:
                walk(value)
    walk(json.loads((RESULTS / tag / 'experiment.json').read_text(encoding='utf-8')))
    drive, gear = found['drive'], found['gearbox']
    return dict(voltage_V=drive['voltage'], current_A=drive['current'], motor_speed_rad_s=drive['speed'], gear_ratio=gear['ratio'],
                axis_speed_deg_s=drive['speed'] / gear['ratio'] * DEG)


def rms(x, mask):
    return float(np.sqrt(np.nanmean(x[mask] ** 2)))


def broken(angle_deg):
    """Wrapped angle with NaN inserted at +-180 deg crossings so that no line is drawn across the wrap."""
    out = angle_deg.astype(float).copy()
    out[1:][np.abs(np.diff(angle_deg)) > 180.0] = np.nan
    return out


def label(ax, letter):
    ax.text(-0.085, 1.02, f'({letter})', transform=ax.transAxes, fontsize=8.5, fontweight='bold', color=INK, va='bottom')


def settle(ax):
    ax.axvspan(0, SETTLE_S, color='#f1f1f1', lw=0, zorder=0)


def save(fig, name):
    for suffix in ('png', 'pdf'):
        fig.savefig(HERE / f'{name}.{suffix}', dpi=300, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('written', name)


def channels(tag):
    col = telemetry(tag)
    c = dict(t=col('time_s'), pe=col('pointing_error_deg'))
    for key, name in (('ta', 'target_azimuth_rad'), ('te', 'target_elevation_rad'), ('ca', 'command_target_azimuth_rad'),
                      ('ce', 'command_target_elevation_rad'), ('aa', 'antenna_azimuth_rad'), ('ae', 'antenna_elevation_rad'),
                      ('roll', 'vessel_roll_rad'), ('pitch', 'vessel_pitch_rad'), ('yaw', 'vessel_yaw_rad'),
                      ('imu_roll', 'imu_roll_measurement'), ('imu_pitch', 'imu_pitch_measurement')):
        c[key] = col(name) * DEG
    c['command_error'] = angle(unit(c['ca'], c['ce']), unit(c['ta'], c['te']))
    c['servo_error'] = angle(unit(c['aa'], c['ae']), unit(c['ca'], c['ce']))
    c['window'] = c['t'] >= SETTLE_S
    c['col'] = col
    return c


def run_numbers(tag):
    s, c = summary(tag), channels(tag)
    m, w = s['runs'][0]['metrics'], c['window']
    check, level = counterfactual_commands(c)
    limits = drive_limits(tag)
    return s, c, dict(
        level_command_rms=rms(level, w), command_rebuild_max_deviation=float(np.nanmax(check[w])),
        voltage_peak=max(m['az_motor_voltage_V__abs_peak'], m['el_motor_voltage_V__abs_peak']),
        current_peak=max(m['az_motor_current_A__abs_peak'], m['el_motor_current_A__abs_peak']),
        limit_time_s=sum(m[f'{ax}_{kind}_limit_duration'] for ax in ('az', 'el') for kind in ('speed', 'current', 'voltage')),
        limits=limits,
        rms=m['pointing_error_deg__rms'], peak=m['pointing_error_deg__abs_peak'], p95=m['pointing_error_deg__percentile'],
        command_rms=rms(c['command_error'], w), servo_rms=rms(c['servo_error'], w),
        roll_rms=m['vessel_roll_rad__rms'] * DEG, roll_peak=m['vessel_roll_rad__abs_peak'] * DEG,
        pitch_rms=m['vessel_pitch_rad__rms'] * DEG, pitch_peak=m['vessel_pitch_rad__abs_peak'] * DEG,
        yaw_peak=m['vessel_yaw_rad__abs_peak'] * DEG, heave_peak=m['vessel_heave_m__abs_peak'],
        imu_roll_error_rms=rms(c['imu_roll'] - c['roll'], w), imu_pitch_error_rms=rms(c['imu_pitch'] - c['pitch'], w),
        wall_s=s['wall_clock_s'], simulated_s=s['simulated_s'], slowdown=s['wall_clock_s'] / s['simulated_s'],
        seed=s['runs'][0]['seed'], source_sha256=s['provenance']['source']['sha256'],
        package_version=s['provenance']['software']['version'], python=s['provenance']['runtime']['python'],
        numpy=s['provenance']['runtime']['numpy'])


def fig3(numbers):
    s, c, n = run_numbers('ex1_geo')
    numbers['geo'] = n
    t = c['t']
    fig, axes = plt.subplots(4, 1, figsize=(7.0, 6.9), sharex=True, gridspec_kw=dict(hspace=0.36))
    ax = axes[0]
    ax.plot(t, c['roll'], color=INK, lw=1.0, label='roll, true')
    ax.plot(t, c['imu_roll'], color=ORANGE, ls=(0, (4, 1.6)), label='roll, inertial-unit measurement')
    ax.plot(t, c['pitch'], color=MUTED, lw=0.9, ls=':', label='pitch, true')
    ax.set_ylabel('angle (deg)')
    ax.legend(ncol=3, loc='lower left', bbox_to_anchor=(0, 1.0), borderaxespad=0.1, handlelength=2.6)
    for ax, true, cmd, ant, name in ((axes[1], 'ta', 'ca', 'aa', 'azimuth (deg)'), (axes[2], 'te', 'ce', 'ae', 'elevation (deg)')):
        ax.plot(t, c[true], color=INK, lw=1.0, label='line of sight')
        ax.plot(t, c[cmd], color=ORANGE, ls=(0, (4, 1.6)), label='commanded')
        ax.plot(t, c[ant], color=BLUE, label='antenna')
        ax.set_ylabel(name)
    axes[1].legend(ncol=3, loc='lower left', bbox_to_anchor=(0, 1.0), borderaxespad=0.1, handlelength=2.6)
    ax = axes[3]
    ax.plot(t, c['pe'], color=BLUE, label='pointing error (antenna to line of sight)')
    ax.plot(t, c['command_error'], color=ORANGE, ls=(0, (4, 1.6)), label='command error (command to line of sight)')
    ax.plot(t, c['servo_error'], color=AQUA, lw=1.0, ls=(0, (1, 1)), label='servo error (antenna to command)')
    ax.set_ylabel('angle (deg)')
    ax.set_ylim(bottom=0)
    ax.set_xlabel('time (s)')
    ax.legend(ncol=1, loc='upper left', borderaxespad=0.2, handlelength=2.6)
    for ax, letter in zip(axes, 'abcd'):
        settle(ax)
        label(ax, letter)
        ax.set_xlim(0, t[-1])
    save(fig, 'fig3_geo_run')


def fig5(numbers):
    s, c, n = run_numbers('ex3_leo_zenith')
    col, t, w = c['col'], c['t'], c['window']
    sat_el = col('satellite_elevation_rad') * DEG
    need = np.abs(col('required_azimuth_rate_rad_s')) * DEG
    limited = col('az_speed_limit_active') > 0.5
    wraps = t[1:][np.abs(np.diff(c['ca'])) > 180.0]
    metrics = s['runs'][0]['metrics']
    first_limit_t = float(t[limited][0]) if limited.any() else float(t[-1])
    late = t >= first_limit_t
    n.update(culmination_el=float(sat_el.max()), culmination_t=float(t[sat_el.argmax()]), el_start=float(sat_el[0]),
             el_end=float(sat_el[-1]), need_peak=float(np.nanmax(need)), need_peak_t=float(t[np.nanargmax(need)]),
             command_wraps=int(len(wraps)), los_wraps=int((np.abs(np.diff(c['ta'])) > 180.0).sum()), first_wrap_t=float(wraps[0]) if len(wraps) else None,
             speed_limit_fraction=metrics['az_speed_limit_fraction'], within_tolerance_fraction=metrics['tracking_available_fraction'],
             first_limit_t=first_limit_t, rms_before_limit=rms(c['pe'], w & ~late), rms_after_limit=rms(c['pe'], late),
             peak_before_limit=float(np.nanmax(c['pe'][w & ~late])),
             satellite=s['satellite'], start_utc=s['simulation_start_utc'])
    # Why the zenith segment fails: rates in pedestal axes, the travel stops and the controller's unwrapped azimuth error.
    step = np.diff(c['ca'])
    step = (step + 180.0) % 360.0 - 180.0                       # azimuth change per sample, ignoring the +-180 deg wrap
    el_stop = col('el_limit_hit') > 0.5
    n.update(command_az_rate_peak=float(np.nanmax(np.abs(step[w[1:]]) / np.diff(t)[w[1:]])),
             deck_los_rate_peak=float(np.nanmax(np.linalg.norm(np.gradient(unit(c['ta'], c['te']), t, axis=0), axis=1)[w]) * DEG),
             satellite_los_rate_peak=float(np.nanmax(col('satellite_los_rate_rad_s')[w]) * DEG),
             deck_zenith_distance_min=float(90.0 - np.nanmax(c['te'][w])),
             long_way_fraction=float(np.mean(np.abs(c['ca'] - c['aa'])[w] > 180.0)),
             el_stop_fraction=float(metrics.get('el_limit_hit_fraction', np.mean(el_stop[w]))),
             el_stop_first_t=float(t[el_stop][0]) if el_stop.any() else None,
             el_stop_last_t=float(t[el_stop][-1]) if el_stop.any() else None)
    numbers['leo_zenith'] = n
    rs, rc, rn = run_numbers('ex3_leo_rising')
    rcol = rc['col']
    rsat = rcol('satellite_elevation_rad') * DEG
    rm = rs['runs'][0]['metrics']
    rn.update(el_start=float(rsat[0]), el_end=float(rsat[-1]), need_peak=float(np.nanmax(np.abs(rcol('required_azimuth_rate_rad_s')))) * DEG,
              speed_limit_fraction=rm['az_speed_limit_fraction'], within_tolerance_fraction=rm['tracking_available_fraction'],
              start_utc=rs['simulation_start_utc'])
    numbers['leo_rising'] = rn

    fig, axes = plt.subplots(4, 1, figsize=(7.0, 6.9), sharex=True, gridspec_kw=dict(hspace=0.36))
    ax = axes[0]
    ax.plot(t, sat_el, color=INK, lw=1.0, label='satellite, level vessel')
    ax.plot(t, c['ce'], color=ORANGE, ls=(0, (4, 1.6)), label='commanded')
    ax.plot(t, c['ae'], color=BLUE, label='antenna')
    ax.axhline(90, color=MUTED, lw=0.6, ls=':')
    ax.text(t[-1], 90.4, 'elevation stop', ha='right', va='bottom', fontsize=6.8, color=MUTED)
    ax.set_ylabel('elevation (deg)')
    ax.set_ylim(top=94)
    ax.legend(ncol=3, loc='lower left', bbox_to_anchor=(0, 1.0), borderaxespad=0.1, handlelength=2.6)
    ax = axes[1]
    ax.plot(t, broken(c['ca']), color=ORANGE, ls=(0, (4, 1.6)), label='commanded')
    ax.plot(t, broken(c['aa']), color=BLUE, label='antenna')
    for y in (-180, 180):
        ax.axhline(y, color=MUTED, lw=0.6, ls=':')
    ax.text(0.6, 172, 'azimuth stops at ±180°', ha='left', va='top', fontsize=6.8, color=MUTED)
    ax.set_ylabel('azimuth (deg)')
    ax.set_yticks([-180, -90, 0, 90, 180])
    ax.set_ylim(-195, 195)
    ax.legend(ncol=2, loc='lower left', bbox_to_anchor=(0, 1.0), borderaxespad=0.1, handlelength=2.6)
    ax = axes[2]
    ax.plot(t, need, color=INK, lw=1.0)
    ax.set_ylabel('required azimuth\nrate (deg/s)')
    ax.set_ylim(bottom=0)
    ax = axes[3]
    ax.plot(t, c['pe'], color=BLUE)
    ax.axhline(1.0, color=MUTED, lw=0.6, ls=':')
    ax.set_ylabel('pointing error (deg)')
    ax.set_ylim(bottom=0)
    ax.set_xlabel('time (s)')
    edges = np.flatnonzero(np.diff(np.concatenate([[0], limited.astype(int), [0]])))
    for ax in axes:
        for a, b in zip(edges[::2], edges[1::2]):
            ax.axvspan(t[a], t[min(b, len(t) - 1)], color='#dcdcdc', lw=0, zorder=0)
        ax.axvline(n['culmination_t'], color=MUTED, lw=0.7, ls='--')
    axes[2].text(n['culmination_t'] - 0.6, axes[2].get_ylim()[1] * 0.93, 'culmination', ha='right', va='top', fontsize=6.8, color=MUTED)
    axes[2].text(0.995, 0.95, 'grey bands: azimuth speed limit active', transform=axes[2].transAxes, ha='right', va='top',
                 fontsize=6.8, color=MUTED, bbox=dict(fc='white', ec='none', pad=1.5))
    for ax, letter in zip(axes, 'abcd'):
        label(ax, letter)
        ax.set_xlim(0, t[-1])
    save(fig, 'fig5_leo_pass')


def fig4(numbers):
    tags = sorted(p.name for p in RESULTS.glob('ex2_*') if (p / 'summary.json').is_file())
    if not tags:
        print('fig4 skipped: no ex2_* results yet')
        return
    cases = sorted((summary(tag) for tag in tags), key=lambda s: s['hs_m'])
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.0, 3.1), gridspec_kw=dict(width_ratios=(1.55, 1.0), wspace=0.32))
    style = {0: dict(color=BLUE, marker='o', dx=-0.17), 1: dict(color=ORANGE, marker='s', dx=0.17)}
    numbers['experiment'] = []
    for i, s in enumerate(cases):
        gains = s['gains']
        by_gain = {g: {r['seed']: r['metrics']['pointing_error_deg__rms'] for r in s['runs'] if r['overrides']['pid.Kp'] == g} for g in gains}
        stats = {a['configuration_hash']: a for a in s['statistics'] if a['metric_id'] == 'pointing_error_deg__rms'}
        for seed in sorted(by_gain[gains[0]]):
            left.plot([i + style[0]['dx'], i + style[1]['dx']], [by_gain[gains[0]][seed], by_gain[gains[1]][seed]], color='#c4c4c4', lw=0.7, zorder=1)
        entry = dict(hs_m=s['hs_m'], tp_s=s['tp_s'], seeds=sorted(by_gain[gains[0]]), duration_s=s['runs'][0]['duration_s'],
                     wall_s=s['wall_clock_s'], simulated_s=s['simulated_s'], gains=gains)
        for k, g in enumerate(gains):
            a = stats[s['configuration_by_gain'][str(g)]]
            x = i + style[k]['dx']
            left.scatter([x] * len(by_gain[g]), list(by_gain[g].values()), s=16, marker=style[k]['marker'], facecolor='white',
                         edgecolor=style[k]['color'], linewidth=0.9, zorder=2, label=f'runs, $K_p$ = {g:g}' if i == 0 else None)
            left.errorbar([x + (0.11 if k else -0.11)], [a['mean']], yerr=[[a['mean'] - a['ci95_low']], [a['ci95_high'] - a['mean']]],
                          fmt=style[k]['marker'], ms=4.5, color=style[k]['color'], capsize=2.5, lw=1.0, zorder=3,
                          label=f'mean and 95% interval, $K_p$ = {g:g}' if i == 0 else None)
            entry[f'kp{g:g}'] = dict(mean=a['mean'], std=a['std'], ci95_low=a['ci95_low'], ci95_high=a['ci95_high'], n=a['n'],
                                     values=by_gain[g])
        p = s['paired_comparison']
        d = [pair['difference'] for pair in p['pairs']]
        right.scatter([i] * len(d), d, s=16, marker='D', facecolor='white', edgecolor=INK, linewidth=0.8, zorder=2,
                      label='paired runs (same seed)' if i == 0 else None)
        q = p['summary']
        right.errorbar([i + 0.16], [q['mean']], yerr=[[q['mean'] - q['ci95_low']], [q['ci95_high'] - q['mean']]], fmt='D', ms=4.5,
                       color=INK, capsize=2.5, lw=1.0, zorder=3, label='mean and 95% interval' if i == 0 else None)
        base = entry[f'kp{gains[0]:g}']
        entry['paired'] = dict(mean=q['mean'], std=q['std'], ci95_low=q['ci95_low'], ci95_high=q['ci95_high'], n=q['n'], differences=d,
                               percent=[pair['percent_change'] for pair in p['pairs']], improved=int(sum(x < 0 for x in d)),
                               excludes_zero=bool(q['ci95_high'] < 0 or q['ci95_low'] > 0),
                               unpaired_ci95_width=unpaired_ci95_width([base['values'][k] for k in sorted(base['values'])],
                                                                       [entry[f'kp{gains[1]:g}']['values'][k] for k in sorted(base['values'])]),
                               ci95_width=q['ci95_high'] - q['ci95_low'])
        # same quantity (mean difference of the two gains), paired vs unpaired two-sample interval from the same runs
        entry['paired']['narrower_than_unpaired'] = entry['paired']['unpaired_ci95_width'] / entry['paired']['ci95_width']
        numbers['experiment'].append(entry)
    names = [f"$H_s$ {s['hs_m']:g} m\n$T_p$ {s['tp_s']:g} s" for s in cases]
    for ax in (left, right):
        ax.set_xticks(range(len(cases)), names)
        ax.set_xlim(-0.55, len(cases) - 0.45)
        ax.grid(axis='x', visible=False)
    left.set_ylabel('RMS pointing error (deg)')
    left.set_ylim(bottom=0)
    left.legend(loc='upper left', borderaxespad=0.2, handletextpad=0.3)
    right.axhline(0, color=MUTED, lw=0.8)
    right.set_ylabel('change in RMS pointing error,\n$K_p$ 120 minus $K_p$ 60 (deg)')
    right.legend(loc='best', borderaxespad=0.2, handletextpad=0.3)
    label(left, 'a')
    label(right, 'b')
    save(fig, 'fig4_experiment')
    pairs = [x for e in numbers['experiment'] for x in e['paired']['percent']]
    numbers['experiment_total'] = dict(
        pairs=len(pairs), improved=sum(e['paired']['improved'] for e in numbers['experiment']),
        mean_percent=float(np.mean(pairs)), mean_reduction_percent=-float(np.mean(pairs)),
        excluding_zero=sum(e['paired']['excludes_zero'] for e in numbers['experiment']))


def advanced_numbers(numbers):
    """Example 4: controller and estimator arms of the advanced mode, from example/results/ex4_advanced/summary.json."""
    if not (RESULTS / 'ex4_advanced' / 'summary.json').is_file():
        print('advanced skipped: no ex4_advanced results yet')
        return
    s = summary('ex4_advanced')
    arm_key = dict(CF_PID='cf_pid', EKF_PID='ekf_pid', CF_LAW='cf_lqi', EKF_LAW='ekf_lqi', IDEAL_PID='ideal_pid')
    diff_key = dict(ekf_pid='ekf_pid', ideal_pid='ideal_pid', law_on_cf='cf_lqi', law_on_ekf='lqi_on_ekf', ekf_law='ekf_lqi')
    pick = ('mean', 'std', 'ci95_low', 'ci95_high', 'n')
    out = dict(seeds=s['seeds'], duration_s=s['runs'][0]['duration_s'], hs_m=s['runs'][0]['hs_m'], tp_s=s['runs'][0]['tp_s'], family=s['family'],
               jobs=s['jobs'], wall_s=s['wall_clock_s'], simulated_s=s['simulated_s'], runs=len(s['runs']), arm={}, diff={})
    for arm, key in arm_key.items():
        st = s['statistics'][arm]
        entry = {name: {k: st[metric][k] for k in pick} for name, metric in (
            ('rms', 'pointing_error_deg__rms'), ('rms_late', 'pointing_error_deg__rms_late'), ('command_rms', 'attitude_command_error_deg__rms'),
            ('servo_az', 'servo_az_error_deg__rms'), ('servo_el', 'servo_el_error_deg__rms'), ('peak', 'pointing_error_deg__abs_peak'))}
        entry['limit_fraction_max'] = max(st[m]['max'] for m in st if m.endswith(('_limit_fraction', '_saturated_fraction')))
        out['arm'][key] = entry
    for name, key in diff_key.items():
        q = s['paired_comparisons'][name]
        d = [pair['difference'] for pair in q['pairs']]
        out['diff'][key] = {k: q['summary'][k] for k in pick}
        out['diff'][key].update(improved=int(sum(x < 0 for x in d)), differences=d,
                                excludes_zero=bool(q['summary']['ci95_high'] < 0 or q['summary']['ci95_low'] > 0))
    out['reduction_percent_ekf_pid'] = 100.0 * (1.0 - out['arm']['ekf_pid']['rms']['mean'] / out['arm']['cf_pid']['rms']['mean'])
    out['lqi_min_zeta'] = min(r['controller_design'][ax]['closed_loop_least_zeta'] for r in s['runs'] if r['arm'].endswith('LAW') for ax in ('az', 'el')) if all('controller_design' in r for r in s['runs']) else None
    out['source_sha256'] = s['provenance']['source']['sha256']
    numbers['advanced'] = out


if __name__ == '__main__':
    numbers = {}
    fig3(numbers)
    fig5(numbers)
    fig4(numbers)
    advanced_numbers(numbers)
    (HERE / 'numbers.json').write_text(json.dumps(numbers, indent=1), encoding='utf-8')
    print('written numbers.json')

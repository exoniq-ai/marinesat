"""Sea-state x heading-maneuver scenario set: definitions + numerical QA (no GUI).

Sea presets are bounded by the existing schema (ocean hs_m 0..4 m, tp_s 2..20 s).
Maneuvers are PRESCRIBED HEADING inputs (application/maneuvers.py); no manoeuvring
model, trajectory, or encounter-angle recomputation exists. Usage:
    python -X utf8 examples/motion_scenarios.py OUT.json [name ...]
"""
import json, math, sys, time
import numpy as np

from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.application.maneuvers import to_overrides
from marine_sat_sim.application.sea_presets import PRESETS, apply_sea_preset
from marine_sat_sim.core.simulation_engine import SimulationEngine

D = math.radians
MANEUVER_HEADING = D(70.)  # keeps the GEO target inside the existing +/-180 deg AZ travel
SCENARIOS = {
    'CALM_STRAIGHT': ('CALM', None, 20.),
    'MODERATE_STRAIGHT': ('MODERATE', None, 20.),
    'MODERATE_PORT': ('MODERATE', dict(type='PORT', initial_heading_rad=MANEUVER_HEADING, change_rad=D(30), rate_rad_s=D(4), start_s=3.), 20.),
    'MODERATE_STARBOARD': ('MODERATE', dict(type='STARBOARD', initial_heading_rad=MANEUVER_HEADING, change_rad=D(30), rate_rad_s=D(4), start_s=3.), 20.),
    'ROUGH_STRAIGHT': ('ROUGH', None, 20.),
    'ROUGH_COURSE_CHANGE': ('ROUGH', dict(type='COURSE CHANGE', initial_heading_rad=MANEUVER_HEADING, target_heading_rad=D(110), rate_rad_s=D(5), start_s=3.), 20.),
    'HIGHEST_COURSE_CHANGE': ('HIGHEST', dict(type='COURSE CHANGE', initial_heading_rad=MANEUVER_HEADING, target_heading_rad=D(30), rate_rad_s=D(5), start_s=3.), 20.),
    'MODERATE_S_CURVE': ('MODERATE', dict(type='S-CURVE', initial_heading_rad=MANEUVER_HEADING, change_rad=D(15), rate_rad_s=D(5), start_s=2., hold_s=1.), 30.),
}


def project_for(name):
    sea, maneuver, duration = SCENARIOS[name]
    project = new_project(); project.duration_s = duration
    apply_sea_preset(project, sea)
    if maneuver:
        project.experiment_overrides = to_overrides(maneuver)
    return project.validate_project(True)


def qa(name):
    project = project_for(name)
    scenario = build_scenario(project)
    started = time.perf_counter()
    rows = SimulationEngine(project.dt_s, project.duration_s).run(scenario)
    wall = time.perf_counter() - started
    col = lambda k: np.array([float(r[k]) for r in rows])
    t = col('time_s'); err = col('pointing_error_deg'); yaw = col('vessel_yaw_rad')
    profile = getattr(scenario.motion, 'heading_profile', None)
    settled = t >= 2.
    result = dict(name=name, sea=SCENARIOS[name][0], hs_m=project.graph.components[0].parameters['hs_m'],
        tp_s=project.graph.components[0].parameters['tp_s'], maneuver=SCENARIOS[name][1] and SCENARIOS[name][1]['type'],
        duration_s=project.duration_s, samples=len(rows), solver_wall_s=wall,
        roll_deg_max=float(np.rad2deg(np.abs(col('vessel_roll_rad')).max())),
        pitch_deg_max=float(np.rad2deg(np.abs(col('vessel_pitch_rad')).max())),
        heave_m_max=float(np.abs(col('vessel_heave_m')).max()),
        heading_start_deg=float(np.rad2deg(yaw[0])), heading_end_deg=float(np.rad2deg(yaw[-1])),
        yaw_rate_deg_s_max=float(np.rad2deg(np.abs(col('vessel_r_rad_s')).max())),
        antenna_az_deg_range=[float(np.rad2deg(col('antenna_azimuth_rad')).min()), float(np.rad2deg(col('antenna_azimuth_rad')).max())],
        antenna_el_deg_range=[float(np.rad2deg(col('antenna_elevation_rad')).min()), float(np.rad2deg(col('antenna_elevation_rad')).max())],
        az_limit_hits=int(sum(bool(r['az_limit_hit']) for r in rows)), el_limit_hits=int(sum(bool(r['el_limit_hit']) for r in rows)),
        pointing_error_deg=dict(max=float(err.max()), max_after_2s=float(err[settled].max()), mean_after_2s=float(err[settled].mean()),
                                p95_after_2s=float(np.percentile(err[settled], 95))),
        prescribed_heading=profile.summary() if profile is not None else None)
    if profile is not None:
        base = new_project(); base.duration_s = project.duration_s; apply_sea_preset(base, SCENARIOS[name][0])
        yaw0 = np.array([float(r['vessel_yaw_rad']) for r in SimulationEngine(base.dt_s, base.duration_s).run(build_scenario(base))])
        result['yaw_minus_seakeeping_minus_prescribed_max_rad'] = float(np.max(np.abs(yaw - yaw0 - profile(t))))
    return result


if __name__ == '__main__':
    names = sys.argv[2:] or list(SCENARIOS)
    out = [qa(n) for n in names]
    json.dump(dict(scenarios=out, presets={k: v.as_dict() for k, v in PRESETS.items()}), open(sys.argv[1], 'w'), indent=2)
    for r in out:
        print(r['name'], 'err max/after2', round(r['pointing_error_deg']['max'], 4), round(r['pointing_error_deg']['max_after_2s'], 4),
              'roll', round(r['roll_deg_max'], 2), 'hdg', round(r['heading_start_deg'], 1), '->', round(r['heading_end_deg'], 1),
              'limits', r['az_limit_hits'], r['el_limit_hits'])

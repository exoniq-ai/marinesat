"""WIND TEST MATRIX (headless scientific runs, no GUI). Same initial condition (MODERATE sea, GEO target):
speeds 0 / 2 / 5 / 10 / 15 / 20 m/s at FROM 30 deg, directions 0 / 30 / 90 / 180 / 270 / 359 / 0 deg at 20 m/s.
25 m/s is outside the existing model input range (0..20 m/s) and is refused by the project schema — reported, not run.
Usage: python -X utf8 examples/wind_matrix.py OUT.json [seconds]
"""
import json, math, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.sea_presets import apply_sea_preset
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.visualization.wind_instrument import toward_rad
from marine_sat_sim.visualization.service_sequence import tracking_reason


def project(speed, from_deg, seconds):
    p = new_project(); p.duration_s = seconds; apply_sea_preset(p, 'MODERATE')
    wind = next(c for c in p.graph.components if c.type == 'wind'); wind.parameters = dict(wind.parameters, speed=float(speed))
    toward = toward_rad(from_deg)
    if toward > math.pi: toward -= 2*math.pi
    p.experiment_overrides = {'scenario.wind_heading_rad': float(toward)}
    return p.validate_project(True)


def run(speed, from_deg, seconds):
    t0 = time.perf_counter(); p = project(speed, from_deg, seconds)
    rows = SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p)); r = rows[-1]
    deg = lambda k: math.degrees(float(r[k]))
    return dict(speed=speed, from_deg=from_deg, az=deg('antenna_azimuth_rad'), el=deg('antenna_elevation_rad'),
                target_az=deg('target_azimuth_rad'), target_el=deg('target_elevation_rad'),
                error_deg=float(r['pointing_error_deg']), max_error_deg=max(float(x['pointing_error_deg']) for x in rows),
                az_wind_torque=float(r['az_wind_torque_Nm']), el_wind_torque=float(r['el_wind_torque_Nm']),
                az_limit=bool(r['az_limit_hit']), el_limit=bool(r['el_limit_hit']),
                az_current_limit=bool(r['az_current_limit_active']), el_current_limit=bool(r['el_current_limit_active']),
                nan=any(isinstance(v, float) and not math.isfinite(v) for v in r.values()),
                reason=tracking_reason(r), wall_s=round(time.perf_counter()-t0, 1))


def main(out, seconds=3.):
    result = dict(seconds=seconds, speeds=[], directions=[], refused=[])
    for s in (0., 2., 5., 10., 15., 20.):
        result['speeds'].append(run(s, 30., seconds)); print(result['speeds'][-1], flush=True)
    try:
        project(25., 30., seconds)
    except Exception as exc:
        result['refused'].append(dict(speed=25., reason=str(exc)[:300]))
    for d in (0., 30., 90., 180., 270., 359., 0.):
        result['directions'].append(run(20., d, seconds)); print(result['directions'][-1], flush=True)
    a, b = result['directions'][-2], result['directions'][-1]
    result['continuity_359_0'] = dict(d_az=abs(a['az']-b['az']), d_el=abs(a['el']-b['el']), d_error=abs(a['error_deg']-b['error_deg']))
    Path(out).write_text(json.dumps(result, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 3.)

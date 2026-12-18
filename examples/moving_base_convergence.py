"""Moving-base 10 s convergence and ON/OFF ablation, preserving 100 Hz sensors/PID."""
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.scenarios.moving_base_demo import MovingBaseDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import write_csv,metrics

def main() -> None:
    folder=Path('outputs/moving_base_demo'); folder.mkdir(parents=True,exist_ok=True)
    steps=[.002,.001,.0005]
    columns=['ship_roll_rad','ship_pitch_rad','ship_yaw_rad','antenna_azimuth_rad',
             'antenna_elevation_rad','az_motor_current_A','el_motor_current_A','pointing_error_rad']
    # Same predeclared 0.1 thresholds; do not loosen to force acceptance.
    thresholds={c:(.05 if c.endswith('_A') else .002) for c in columns}
    runs=[]; first=None
    for dt in steps:
        rows=SimulationEngine(dt,10).run(MovingBaseDemo(dt))
        if first is None: first=rows
        runs.append(np.array([[r[c] for c in columns] for r in rows])[::round(.002/dt)])
        print(f'Completed moving-base dt={dt}',flush=True)
    comparisons=[]
    for j in (0,1):
        errors=dict(zip(columns,np.max(np.abs(runs[j]-runs[2]),axis=0).tolist()))
        comparisons.append(dict(dt_s=steps[j],reference_dt_s=.0005,max_absolute_errors=errors,
                                passed=all(errors[c]<=thresholds[c] for c in columns)))
    report=dict(duration_s=10,steps_s=steps,thresholds=thresholds,comparisons=comparisons,
                passed=all(c['passed'] for c in comparisons))
    (folder/'convergence.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    off=SimulationEngine(.002,10).run(MovingBaseDemo(.002,moving_base_enabled=False))
    difference={}
    for a in ('az','el'):
        delta=np.array([x[a+'_motor_current_A']-y[a+'_motor_current_A'] for x,y in zip(first,off)])
        difference[a+'_rms_current_difference_A']=float(np.sqrt(np.mean(delta**2)))
        difference[a+'_peak_current_difference_A']=float(np.max(np.abs(delta)))
    ablation=dict(duration_s=10,time_step_s=.002,base_on=metrics(first),base_off=metrics(off),difference=difference,
        interpretation='Base velocity/acceleration inertial terms disabled only; same ship/PID/target demand/gravity. Not a physical stationary ship.',
        target_demand_max_difference_rad=max(abs(x[c]-y[c]) for x,y in zip(first,off)
            for c in ['command_target_azimuth_rad','command_target_elevation_rad']))
    write_csv(folder/'base_off_10s.csv',off)
    (folder/'base_on_off.json').write_text(json.dumps(ablation,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2)); print(json.dumps(ablation,indent=2))
    if not report['passed'] or not all(v>1e-8 for v in difference.values()):
        raise SystemExit('Convergence or ON/OFF gate failed')

if __name__=='__main__': main()

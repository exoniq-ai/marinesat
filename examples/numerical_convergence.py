"""Predeclared common-grid convergence gates at 2, 1, 0.5 ms over ten seconds."""
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine

def main() -> None:
    """Keep physical sample periods/seeds unchanged across integration grids."""
    steps=[.002,.001,.0005]
    columns=['ship_roll_rad','ship_pitch_rad','ship_yaw_rad','antenna_azimuth_rad',
             'antenna_elevation_rad','az_motor_current_A','el_motor_current_A','pointing_error_rad']
    # Absolute common-grid bounds declared before running the study.
    tolerances={name:(0.05 if name.endswith('_A') else .002) for name in columns}
    runs=[]
    for dt in steps:
        rows=SimulationEngine(dt,10).run(SyntheticIntegrationDemo(dt))
        runs.append(np.array([[r[c] for c in columns] for r in rows])[::round(.002/dt)])
        print(f'Finished dt={dt}',flush=True)
    comparisons=[]
    for index in (0,1):
        errors=dict(zip(columns,np.max(np.abs(runs[index]-runs[2]),axis=0).tolist()))
        comparisons.append(dict(dt_s=steps[index],reference_dt_s=steps[2],max_absolute_errors=errors,
            passed=all(errors[c]<=tolerances[c] for c in columns)))
    report=dict(scenario='synthetic_integration_demo',duration_s=10,steps_s=steps,
                thresholds=tolerances,comparisons=comparisons,passed=all(c['passed'] for c in comparisons),
                note='Same sensor noise draws at 100 Hz; quantization/stop events can limit asymptotic order.')
    path=Path('outputs/synthetic_integration_demo/convergence.json')
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
    if not report['passed']:
        raise SystemExit('Convergence gate failed')

if __name__=='__main__':
    main()

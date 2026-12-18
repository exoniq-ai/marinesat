"""Run a reproducible synthetic fixture and export CSV plus eight non-GUI plots."""
import argparse
from pathlib import Path
import json
import os
import numpy as np
os.environ.setdefault('MPLCONFIGDIR',str(Path('outputs/.matplotlib').resolve()))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from marine_sat_sim.scenarios.scenario import SyntheticIntegrationDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.logger import write_results

def plots(folder: Path, rows: list[dict], scenario: SyntheticIntegrationDemo) -> None:
    """All plots identify synthetic status and physical units."""
    time = [r['time_s'] for r in rows]
    specs = [
        ('01_jonswap_spectrum','JONSWAP spectrum',None,'S(omega) [m² s/rad]'),
        ('02_wave_elevation','Wave elevation',['wave_elevation_m'],'Elevation [m]'),
        ('03_ship_attitude','Ship attitude',['ship_roll_rad','ship_pitch_rad','ship_yaw_rad'],'Angle [rad]'),
        ('04_az_tracking','Azimuth tracking',['target_azimuth_rad','antenna_azimuth_rad'],'Angle [rad]'),
        ('05_el_tracking','Elevation tracking',['target_elevation_rad','antenna_elevation_rad'],'Angle [rad]'),
        ('06_az_current','Azimuth motor current',['az_motor_current_A'],'Current [A]'),
        ('07_el_current','Elevation motor current',['el_motor_current_A'],'Current [A]'),
        ('08_pointing_error','Pointing error',['pointing_error_deg'],'Error [deg]')]
    for name,title,columns,ylabel in specs:
        fig,ax = plt.subplots(figsize=(10,4),layout='constrained')
        if columns is None:
            ax.plot(scenario.waves.omega,scenario.waves.spectrum)
            ax.set_xlabel('Angular frequency [rad/s]')
        else:
            for column in columns:
                ax.plot(time,[r[column] for r in rows],label=column,linewidth=1)
            ax.set_xlabel('Time [s]')
            if len(columns)>1:
                ax.legend(fontsize=8)
        ax.set_ylabel(ylabel)
        ax.set_title(title+' | synthetic_integration_demo (unvalidated)',fontsize=11)
        ax.grid(alpha=0.3)
        fig.savefig(folder/(name+'.png'),dpi=150)
        plt.close(fig)

def main() -> None:
    """CLI entry point; default 60 s at 2 ms."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=60)
    parser.add_argument('--dt',type=float,default=0.002)
    parser.add_argument('--output',type=Path,default=Path('outputs/synthetic_integration_demo'))
    args = parser.parse_args()
    scenario = SyntheticIntegrationDemo(args.dt)
    rows = SimulationEngine(args.dt,args.duration).run(scenario)
    metadata = write_results(args.output,rows,scenario,args.duration)
    plots(args.output,rows,scenario)
    print(json.dumps({k:metadata[k] for k in ['scenario_name','status','simulation_duration_s','time_step_s','number_of_samples','pointing']},indent=2))

if __name__ == '__main__':
    main()

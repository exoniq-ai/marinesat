"""Run v0.2 without writing v0.1 outputs; 14 headless engineering plots."""
import argparse
import json
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR',str(Path('outputs/.matplotlib').resolve()))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from marine_sat_sim.scenarios.moving_base_demo import MovingBaseDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import baseline_hashes,write_report,read_rows

def plots(folder: Path,rows: list[dict],old: list[dict]) -> None:
    """Plot signs, units and baseline provenance explicitly."""
    specs=[('ship_attitude',['ship_roll_rad','ship_pitch_rad','ship_yaw_rad'],'Angle [rad]'),
        ('angular_rates',[f'ship_{a}_rad_s' for a in ('p','q','r')],'Angular rate [rad/s]'),
        ('angular_accelerations',[f'ship_{a}_dot_rad_s2' for a in ('p','q','r')],'Angular acceleration [rad/s²]'),
        ('mount_acceleration',[f'mount_accel_{a}_m_s2' for a in ('x','y','z')],'Acceleration [m/s²]'),
        ('base_disturbance',[f'{a}_base_disturbance_torque_Nm' for a in ('az','el')],'Joint torque [N m]'),
        ('gravity',[f'{a}_gravity_torque_Nm' for a in ('az','el')],'Applied joint torque [N m]'),
        ('wind',[f'{a}_wind_torque_Nm' for a in ('az','el')],'Applied joint torque [N m]'),
        ('az_tracking',['target_azimuth_rad','antenna_azimuth_rad'],'Angle [rad]'),
        ('el_tracking',['target_elevation_rad','antenna_elevation_rad'],'Angle [rad]'),
        ('az_current',['az_motor_current_A'],'Current [A]'),('el_current',['el_motor_current_A'],'Current [A]'),
        ('pointing',['pointing_error_deg'],'Error [deg]'),
        ('baseline_current',['az_motor_current_A','el_motor_current_A'],'Current [A]'),
        ('baseline_pointing',['pointing_error_deg'],'Error [deg]')]
    for i,(name,columns,ylabel) in enumerate(specs,1):
        fig,ax=plt.subplots(figsize=(11,4.5),layout='constrained')
        for c in columns:
            ax.plot([r['time_s'] for r in rows],[r[c] for r in rows],label='v0.2 '+c,linewidth=1)
            if i>=13:
                ax.plot([r['time_s'] for r in old],[r[c] for r in old],label='v0.1 '+c,linewidth=1,linestyle='--')
        ax.set(xlabel='Time [s]',ylabel=ylabel,title=name.replace('_',' ')+' | synthetic / unvalidated')
        ax.grid(alpha=.3); ax.legend(fontsize=8)
        fig.savefig(folder/f'{i:02d}_{name}.png',dpi=140); plt.close(fig)

def main() -> None:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=60)
    parser.add_argument('--dt',type=float,default=.002)
    parser.add_argument('--output',type=Path,default=Path('outputs/moving_base_demo'))
    args=parser.parse_args()
    baseline=Path('outputs/synthetic_integration_demo'); hashes=baseline_hashes(baseline)
    scenario=MovingBaseDemo(args.dt)
    print('Running moving_base_demo',flush=True)
    rows=SimulationEngine(args.dt,args.duration).run(scenario)
    metadata=write_report(args.output,rows,scenario,args.duration,baseline,hashes)
    plots(args.output,rows,read_rows(baseline/'results.csv'))
    print(json.dumps(metadata['metrics'],indent=2))

if __name__=='__main__': main()

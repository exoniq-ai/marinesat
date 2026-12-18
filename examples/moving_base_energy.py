"""Numerical energy evidence: conservative mechanism and powered fixed-base plant."""
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.scenarios.moving_base_demo import MovingBaseDemo,synthetic_bodies
from marine_sat_sim.antenna.moving_base import MovingBaseMechanism,BaseMotion
from marine_sat_sim.core.solver import rk4

def energy_experiments() -> dict:
    """Predeclared tolerance 1e-7 J; electrical work includes magnetic storage."""
    base=BaseMotion.fixed(); mech=MovingBaseMechanism(synthetic_bodies())
    state=np.array([.3,.6,.4,-.2]); initial=sum(mech.energy(state[:2],state[2:],base))
    def conservative(t,y):
        m,h,_=mech.terms(y[:2],y[2:],base)
        return np.r_[y[2:],np.linalg.solve(m,-h)]
    max_error=0
    for k in range(1000):
        state=rk4(conservative,k*.001,state,.001)
        max_error=max(max_error,abs(sum(mech.energy(state[:2],state[2:],base))-initial))
    demo=MovingBaseDemo(limits_enabled=False); plant=demo.plant
    # [two motor states, electrical energy, resistive loss, mechanical loss, EM work]
    state=np.array([.1,.2,3.,.2,-.1,8.,0,0,0,0],dtype=float)
    def stored(y):
        q,qd,i=plant.coordinates(y[:6])
        mechanical=sum(mech.energy(q,qd,base))
        magnetic=.5*sum(m.parameters.inductance_H*x*x for m,x in zip(plant.motors,i))
        return mechanical,magnetic
    start_mechanical,start_magnetic=stored(state)
    def powered(t,y):
        solved=plant.solve(y[:6],np.array([2.,3.]),base)
        _,qd,i=plant.coordinates(y[:6])
        resistance=sum(m.parameters.resistance_ohm*x*x for m,x in zip(plant.motors,i))
        return np.r_[solved['derivative'],solved['voltage']@i,resistance,plant.friction(qd)@qd,solved['drive']@qd]
    for k in range(500):
        state=rk4(powered,k*.001,state,.001)
        q,_,_=plant.coordinates(state[:6])
        if np.any(q<=plant.lower) or np.any(q>=plant.upper):
            raise RuntimeError('Energy experiment must remain free of impacts')
    end_mechanical,end_magnetic=stored(state)
    electrical,resistance,mechanical_loss,work=state[6:]
    total_residual=(end_mechanical-start_mechanical)+(end_magnetic-start_magnetic)-electrical+resistance+mechanical_loss
    mechanical_residual=end_mechanical-start_mechanical-work+mechanical_loss
    report=dict(conservative=dict(duration_s=1,dt_s=.001,max_energy_drift_J=float(max_error),
        meaning='Unforced rigid mechanism, circuits disconnected, gravity active; no damping or contact'),
        powered=dict(duration_s=.5,dt_s=.001,electrical_input_energy_J=float(electrical),
        electromagnetic_work_J=float(work),resistive_loss_J=float(resistance),mechanical_dissipation_J=float(mechanical_loss),
        mechanical_energy_change_J=end_mechanical-start_mechanical,magnetic_energy_change_J=end_magnetic-start_magnetic,
        total_balance_residual_J=float(total_residual),mechanical_balance_residual_J=float(mechanical_residual)),
        threshold_J=1e-7,passed=bool(max(max_error,abs(total_residual),abs(mechanical_residual))<1e-7))
    return report

def main() -> None:
    report=energy_experiments()
    folder=Path('outputs/moving_base_demo'); folder.mkdir(parents=True,exist_ok=True)
    (folder/'energy_validation.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))
    if not report['passed']: raise SystemExit('Energy validation failed')

if __name__=='__main__': main()

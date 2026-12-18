"""Fresh NEXT8 numerical evidence. Existing references are read-only."""
import hashlib
import json
from pathlib import Path
import sys
from marine_sat_sim.application.project import new_project,load_project
from marine_sat_sim.application.service import build_scenario,telemetry
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows
from marine_sat_sim.parametric.assembly import from_project,hot_swap
from marine_sat_sim.parametric.runs import run_configuration,compare_runs,load_configuration
from marine_sat_sim.parametric.presentation import bridge_message
from marine_sat_sim.parametric.models import canonical

ROOT=Path(__file__).resolve().parents[1]


def run(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    p=new_project();p.duration_s=.2
    config=from_project(p)
    baseline=run_configuration(config,out/'baseline')
    modified=hot_swap(config,'az_motor',generic_catalog().definitions['generic.motor.higher_k'])
    rows=run_configuration(modified,out/'modified')
    replay=run_configuration(load_configuration(out/'modified/configuration.json'),out/'repeat')
    assert rows==replay
    visual=modified.model_copy(deep=True)
    visual.components['az_motor'].visual_asset_id='visual.unsupplied.motor'
    visual_rows=run_configuration(visual,out/'visual_only')
    assert visual_rows==rows and visual.scientific_fingerprint==modified.scientific_fingerprint
    report=dict(comparison=compare_runs(out/'baseline',out/'modified'),repeat_exact=rows==replay,
        visual_only_science_exact=visual_rows==rows,validation='NOT_PHYSICALLY_VALIDATED')
    for name,c,r in [('baseline',config,baseline),('modified',modified,rows),('visual_only',visual,visual_rows)]:
        (out/(name+'_bridge.json')).write_text(canonical(bridge_message(c,r[-1])),encoding='utf-8')
    expected=read_rows(ROOT/'outputs/gui_milestone_0_4_1/physics_before.csv')
    frozen=load_project(ROOT/'outputs/gui_milestone_0_4_1/physics_reference.msatproj')
    actual=SimulationEngine(frozen.dt_s,frozen.duration_s).run(build_scenario(frozen))
    report['frozen']=dict(exact=expected==actual,rows=len(actual),channels=len(actual[0]),
        maximum_absolute_difference=max(abs(float(x[k])-float(y[k])) for x,y in zip(expected,actual) for k in x))
    assert expected==actual
    geo=load_project(ROOT/'outputs/geo_tracking/turksat5b.msatproj')
    actual=[telemetry(r) for r in SimulationEngine(geo.dt_s,geo.duration_s).run(build_scenario(geo))]
    report['geo_controls']=[]
    for path in sorted((ROOT/'outputs/geo_tracking/experiments').glob('*/runs/*/payload/*/results.csv')):
        expected=read_rows(path)
        exact=len(actual)==len(expected) and all(all(row.get(k)==v for k,v in ref.items()) for row,ref in zip(actual,expected))
        report['geo_controls'].append(dict(path=path.relative_to(ROOT).as_posix(),rows=len(expected),channels=len(expected[0]),exact=exact))
        assert exact
    assert report['geo_controls']
    locks=json.loads((ROOT/'outputs/milestone_0_5_1/v2/baseline_hashes.json').read_text())
    changed=[name for name,h in locks.items() if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=h]
    report['locked_files']=len(locks);report['changed_locked_files']=changed
    assert not changed
    (out/'acceptance.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k!='comparison'},indent=2))


if __name__=='__main__':run(sys.argv[1])

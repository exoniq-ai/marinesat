"""Full-scope evidence aggregation with fresh frozen physics reproduction."""
import hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows,write_csv
from marine_sat_sim.experiments.store import atomic_json
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/foundation_phase_1'

def run():
    old=ROOT/'outputs/gui_milestone_0_4_1'
    expected=read_rows(old/'physics_before.csv');p=load_project(old/'physics_reference.msatproj')
    actual=SimulationEngine(p.dt_s,p.duration_s).run(build_scenario(p));write_csv(OUT/'physics_after.csv',actual)
    frozen=json.loads((ROOT/'outputs/milestone_0_5_1/v2/baseline_hashes.json').read_text())
    changed=[name for name,h in frozen.items() if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=h]
    inventory=json.loads((OUT/'data_inventory.json').read_text())
    data_changed=[r['path'] for r in inventory if hashlib.sha256((ROOT/r['path']).read_bytes()).hexdigest()!=r['sha256']]
    tests=ET.parse(OUT/'pytest.xml').getroot().find('testsuite').attrib
    report=dict(pytest=tests,physics=dict(exact=actual==expected,rows=len(actual),channels=len(actual[0]),
        max_difference=max(abs(float(x[k])-float(y[k])) for x,y in zip(expected,actual) for k in x)),
        frozen_changed=changed,veriler_changed=data_changed)
    reports={}
    for name,file in {'gui':'v/final_gui/gui_test_report.json','visual':'v/visual_regression_report.json',
                      'experiments':'x/gui_test_report.json','components':'c/selection_sync_report.json','integrated':'i/interaction_report.json'}.items():
        path=OUT/file
        if path.exists():
            data=json.loads(path.read_text());reports[name]=dict(passed=data.get('passed',False) and 'checks' in data,checks=len(data.get('checks',{})))
    report['native_suites']=reports
    report['complete']=tests['failures']=='0' and tests['errors']=='0' and actual==expected and not changed and not data_changed and len(reports)==5 and all(r['passed'] for r in reports.values())
    atomic_json(OUT/'verification.json',report);print(json.dumps(report,indent=2))
    assert actual==expected and not changed and not data_changed
    return report
if __name__=='__main__':run()
